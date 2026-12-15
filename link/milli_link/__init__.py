"""MILLI-Grus 1.0 plug-in for trusted local model interpreters."""

import atexit
import hashlib
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import time

import numpy as np

from .contract import match, packet, public
from .wire import decode, encode, receive, require, send, VERSION


def duration(value):
    require(type(value) in (int, float) and 0 < value <= 3600, 'time limit (s)')
    return float(value)


def valid_name(name):
    return type(name) is str and name != 'direct' and re.fullmatch(r'[A-Za-z][A-Za-z0-9_.-]{0,63}', name)


class Skill:
    def __init__(self, owner, name):
        self.owner, self.name = owner, name

    def act(self, obs):
        return self.owner.act(obs, self.name)


class Link:
    def __init__(self, port, conf):
        p = self.port = public(port)
        path = Path(conf)
        require(
            path.is_absolute() and path.is_file(), 'MILLI_POLICY_CONFIG must be an absolute filename'
        )
        raw = path.read_bytes()
        cfg = decode(raw)
        match(p, cfg)
        self.timeout = duration(cfg.get('timeout_s', 30))
        startup = duration(cfg.get('startup_s', 90))
        self.width = cfg.get('width')
        script = (path.parent / cfg['script']).resolve(strict=True)
        require(script.is_file() and script.suffix == '.py', 'Python adapter required')
        sha = hashlib.sha256(script.read_bytes()).hexdigest()
        exe = Path(cfg.get('python', sys.executable))
        require(exe.is_absolute() and exe.is_file(), 'absolute interpreter path')
        env = {k: v for k, v in os.environ.items() if k in ('HOME', 'LANG', 'LC_ALL', 'TMPDIR')}
        env.update(
            PATH=str(exe.parent) + ':/usr/bin:/bin',
            CUDA_VISIBLE_DEVICES='',
            OMP_NUM_THREADS='1',
            MKL_NUM_THREADS='1',
            OPENBLAS_NUM_THREADS='1',
            NUMEXPR_NUM_THREADS='1',
            RAYON_NUM_THREADS='1',
            BLIS_NUM_THREADS='1',
            OMP_THREAD_LIMIT='2',
            HF_HUB_OFFLINE='1',
            TRANSFORMERS_OFFLINE='1',
        )
        if os.name == 'nt':
            # A fresh environment must allow the Windows loader to find system DLLs.
            for name in ('SYSTEMROOT', 'WINDIR', 'TEMP', 'TMP', 'USERPROFILE', 'LOCALAPPDATA'):
                if name in os.environ:
                    env[name] = os.environ[name]
            env['PATH'] = os.pathsep.join((str(exe.parent), str(Path(env['SYSTEMROOT']) / 'System32')))
        self.serial = 0
        self.closed = False
        self.ready = False
        self.queries = self.calls = 0
        self.proc = None
        self.pending = None
        self.sock, peer = socket.socketpair()
        try:
            with peer:
                cmd = [
                    str(exe),
                    '-I',
                    '-B',
                    '-u',
                    str(Path(__file__).with_name('worker.py').resolve()),
                    'share' if os.name == 'nt' else str(peer.fileno()),
                ]
                self.proc = subprocess.Popen(
                    cmd,
                    stdin=subprocess.PIPE if os.name == 'nt' else subprocess.DEVNULL,
                    stdout=sys.stderr,
                    env=env,
                    pass_fds=() if os.name == 'nt' else (peer.fileno(),),
                    cwd=script.parent,
                )
                if os.name == 'nt':
                    # Only the new process receives the socket duplication data.
                    channel = self.proc.stdin
                    with channel:
                        channel.write(peer.share(self.proc.pid))
            meta, arrays = self.call(
                'open',
                dict(port=p, settings=cfg.get('settings', {}), script=str(script), sha256=sha),
                {},
                startup,
            )
            names = meta['skills']
            # Windows venv launchers may start python.exe as a child. The private
            # pipe goes only to our worker, whose PID or immediate parent must match.
            own_worker = (meta['pid'] == self.proc.pid or
                          (os.name == 'nt' and meta['parent_pid'] == self.proc.pid))
            require(
                not arrays
                and own_worker and meta['pid'] != os.getpid()
                and type(names) is list
                and len(names) <= 64
                and all(valid_name(n) for n in names)
                and len(names) == len(set(names)),
                'model handshake',
            )
            self.skills = {n: Skill(self, n) for n in names}
            self.identity = dict(
                link=VERSION,
                python=meta['python'],
                numpy=meta['numpy'],
                script_sha256=sha,
                config_sha256=hashlib.sha256(raw).hexdigest(),
                interface_sha256=hashlib.sha256(encode(p)).hexdigest(),
                profile=p['profile'],
            )
            atexit.register(self.close)
        except BaseException:
            self.close()
            raise

    @property
    def decision(self):
        return dict(self.identity, queries=self.queries, skill_calls=self.calls)

    def call(self, op, data, arrays, seconds=None):
        require(not self.closed, 'link closed')
        self.serial += 1
        end = time.monotonic() + (self.timeout if seconds is None else seconds)
        try:
            send(self.sock, dict(op=op, id=self.serial, **data), arrays, end)
            info, a = receive(self.sock, end, limit=64 * 64 * 8)
            require(type(info.get('id')) is int and info['id'] == self.serial, 'response ID')
            if 'error' in info:
                raise RuntimeError('model raised ' + str(info['error'])[:80] + ' during ' + op)
            require(info.get('op') == op, 'response type')
            return info, a
        except BaseException:
            self.close()
            raise

    def reset(self):
        _, a = self.call('reset', {}, {})
        require(not a, 'reset response')
        self.queries = self.calls = 0
        self.ready = True
        self.pending = None

    def act(self, obs, skill=None):
        try:
            require(self.ready and not self.closed, 'reset before use')
            minimum = 1
            if skill is None:
                require(self.pending is None, 'unconsumed dispatch')
                self.queries += 1
            else:
                require(
                    self.pending is not None and (skill, obs.get('subtask')) == self.pending[:2],
                    'skill dispatch',
                )
                minimum = self.pending[2]
                self.pending = None
                self.calls += 1
            p = self.port
            text, arrays = packet(p, self.width, obs, skill)
            info, values = self.call('act', dict(text=text, skill=skill), arrays)
            if 'route' in info:
                require(skill is None and not values, 'recursive or ambiguous dispatch')
                d = info['route']
                require(
                    type(d) is dict and set(d) == {'skill', 'instruction', 'execute'}, 'route format'
                )
                name, instr, n = d['skill'], d['instruction'], d['execute']
                require(
                    name in self.skills
                    and type(instr) is str
                    and 0 < len(instr) <= 768
                    and type(n) is int
                    and 1 <= n <= p['chunk'],
                    'invalid skill or horizon',
                )
                from precisionbench import Invoke

                self.pending = (name, instr, n)
                return Invoke(name, instr, n)
            require(set(values) == {'actions'}, 'missing actions')
            u = values['actions']
            require(
                u.dtype == np.float64 and u.ndim in (1, 2) and u.shape[-1] == len(p['low']),
                'action type or dimension',
            )
            require(minimum <= (len(u) if u.ndim == 2 else 1) <= p['chunk'], 'action chunk')
            require(
                np.isfinite(u).all() and np.all(u >= p['low']) and np.all(u <= p['high']),
                'invalid action bounds',
            )
            return u.copy()
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.closed:
            return
        self.closed = True
        atexit.unregister(self.close)
        with self.sock:
            try:
                send(self.sock, dict(id=self.serial + 1, op='close'), {}, time.monotonic() + 0.1)
            except OSError:
                pass
        if self.proc is not None:
            for stop in (self.proc.terminate, self.proc.kill):
                try:
                    self.proc.wait(timeout=0.5)
                    return
                except subprocess.TimeoutExpired:
                    stop()
            self.proc.wait(timeout=3)


def make(port):
    policy = Link(port, os.environ['MILLI_POLICY_CONFIG'])
    return (policy, policy.skills) if policy.skills else policy
