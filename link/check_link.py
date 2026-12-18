"""Offline transport checks with the current robot contract and synthetic RGB."""

import argparse
from contextlib import contextmanager
import dataclasses
import json
import os
from pathlib import Path
import socket
import struct
import sys
import tempfile

import numpy as np
import gymnasium
from milli_link import contract, wire

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('grus', type=Path, nargs='?', default=HERE.parent/'runner')
parser.add_argument('--workcell', type=Path, default=HERE.parent/'engine')
parser.add_argument('--python', default=sys.executable, help='absolute model-side Python with NumPy')
args = parser.parse_args()
root = args.workcell.resolve()
sys.path[:0] = [str(root.parent), str(root), str(args.grus.resolve())]
os.chdir(root)
from precisionbench import Harness, ProtocolSpec  # noqa: E402
from precisionbench.core import fingerprint  # noqa: E402
from precisionbench.evaluation import factory  # noqa: E402
from engine.milli_robots.rig import compile_model  # noqa: E402
from engine.milli_robots.motion import Arm  # noqa: E402
from engine.milli_robots import signals  # noqa: E402


def check(test, message):
    if not test:
        raise ValueError(message)


def registered(key, task, hand, width=320):
    m, chains, rig = compile_model(key)
    arms = tuple(Arm(m, c) for c in chains if hand == "both" or c.side == hand)
    proto = ProtocolSpec(command="joint", cameras=rig.keys, hz=50, stride=2, width=width).validate()
    return signals.interface(task, key, proto, signals.bounds(arms, "joint"), arms, rig)


port = registered("piper", "electronics.power.type_c/v2", "right")
samples = []
for i in range(3):
    o = {k: np.zeros(n) for k, n in dict(q=6, target_q=6, dq=6, gripper=1, target_gripper=1,
                                        tcp=7, finger_q=2).items()}
    q = .5*(np.asarray(port.low)+np.asarray(port.high))
    o.update(instruction="Hold", images={k: np.full((240, 320, 3), j+i//2, np.uint8)
                                        for j, k in enumerate(port.cameras)},
             exposure_s=np.array([i//2*.04]), time_s=np.array([i*.02]), target_q=q[:-1],
             target_gripper=q[-1:])
    samples.append(o)
digest = [fingerprint(o) for o in samples]
actions = np.stack([q, q])
flags = [(False, False), (False, True)]
expected = json.loads((HERE / 'example.json').read_bytes())
create = factory('milli_link:make')
log = dict(
    mode="current robot contract and synthetic RGB",
    host_python=sys.version.split()[0],
    host_numpy=np.__version__,
    denied=[],
    probes=[],
)


class Saved:
    protocol = ProtocolSpec(cameras=tuple(port.cameras), maximum_chunk=port.chunk)
    action_space = gymnasium.spaces.Box(np.array(port.low), np.array(port.high), dtype=np.float64)

    def reset(self, *, seed):
        self.i = 0
        return samples[0], {}

    def step(self, u):
        check(np.array_equal(u, actions[self.i]), 'saved action changed')
        term, trunc = flags[self.i]
        self.i += 1
        return samples[self.i], 0.0, term, trunc, {}


@contextmanager
def policy(mode, port_=port, opts=None):
    cfg = dict(expected, python=args.python)
    if not port_.cameras:
        cfg.pop('width')
    if mode in ('direct', 'route'):
        cfg.update(script=str(HERE / 'example.py'), settings=dict(dispatch=mode == 'route'))
    else:
        cfg.update(script=str(HERE / 'check_worker.py'), settings=dict(mode=mode))
    if opts:
        cfg.update(opts)
    with tempfile.TemporaryDirectory(prefix='milli-link-') as d:
        path = Path(d) / 'test.json'
        path.write_text(json.dumps(cfg))
        original = os.environ.get('MILLI_POLICY_CONFIG')
        os.environ['MILLI_POLICY_CONFIG'] = str(path)
        try:
            obj = create(port_)
            p, skills = obj if isinstance(obj, tuple) else (obj, {})
            try:
                check(p.proc.pid != os.getpid(), 'same pid')
                yield p, skills
            finally:
                p.close()
                check(p.proc.poll() is not None, 'model process leaked')
        finally:
            if original is None:
                os.environ.pop('MILLI_POLICY_CONFIG', None)
            else:
                os.environ['MILLI_POLICY_CONFIG'] = original


for mode in ('direct', 'route', 'chunk'):
    with policy(mode) as (p, skills):
        h = Harness(Saved(), p, skills)
        h.reset(0)
        while not h.done:
            h.tick()
        k = 1 if mode == 'chunk' else 2
        check(h.steps == 2 and len(h.events) == k and h.hashes == digest, 'native Harness trace')
        check(
            all(
                v['policy'] == dict(direct='direct', route='hold', chunk='audit')[mode] for v in h.events
            ),
            'policy',
        )
        check(np.array_equal(np.stack(h.actlog), actions), 'action array')
        check(p.decision['skill_calls'] == (0 if mode == 'direct' else k), 'routing count')
        log['probes'].append(
            dict(
                mode=mode,
                queries=k,
                steps=h.steps,
                events=[x['planned'] for x in h.events],
                exact_actions=True,
                same_observation_chain=True,
            )
        )
        log.update(worker_python=p.decision['python'], worker_numpy=p.decision['numpy'])


with policy('digest') as (p, skills):
    checked = []
    for reset in (1, 2):
        p.reset()
        for o, want in zip(samples, digest):
            req = p.act(o)
            check(req.instruction == str(reset) + '/' + want, 'child byte or reset mismatch')
            skills[req.name].act(dict(o, subtask=req.instruction))
            if reset == 1:
                checked.append(want)
    log.update(worker_digests=checked, resets=reset)


def reject(label, fn, exc=ValueError, part=''):
    try:
        fn()
    except exc as e:
        if part and part not in str(e):
            raise
        log['denied'].append(label)
    else:
        raise AssertionError('accepted ' + label)


base = contract.public(port)
raw = samples[0]
for field, bad in [
    ('arm', 'panda'),
    ('task', 'other'),
    ('hz', 20),
    ('dim', 8),
    ('start', 'handoff'),
    ('profile', 'rgb'),
    ('action', 'delta_tool'),
    ('cameras', list(reversed(port.cameras))),
    ('calibration_sha256', '0' * 64),
]:
    cfg = dict(expected, match={**expected['match'], field: bad})
    reject('wrong ' + field, lambda: contract.match(base, cfg), ValueError, 'model mismatch: ' + field)

reject(
    'unmounted camera',
    lambda: contract.public(dataclasses.replace(port, cameras=['head', 'room'])),
    ValueError,
    'unregistered',
)
reject(
    'privileged socket leaked', lambda: contract.packet(base, 320, dict(raw, socket=np.zeros(7)), None)
)
reject(
    'unexpected third view',
    lambda: contract.packet(
        base, 320, dict(raw, images={**raw['images'], 'third': raw['images']['head']}), None
    ),
)
reject('RGB width', lambda: contract.packet(base, 640, raw, None))
reject('uncalibrated width', lambda: contract.match(base, dict(expected, width=640)))
reject('unsupported control rate', lambda: contract.public(dataclasses.replace(port, hz=800)))
reject(
    'future exposure', lambda: contract.packet(base, 320, dict(raw, exposure_s=np.array([1.0])), None)
)
reject('subtask on direct', lambda: contract.packet(base, 320, dict(raw, subtask='other'), None))
reject('duplicate key', lambda: wire.decode('{"a":1,"a":2}'))
reject('unbounded payload', lambda: wire.describe([['x', '<f8', [1024, 1024, 256]]], wire.MAX_BYTES))
reject('object payload', lambda: wire.describe([['x', '|O', [1]]], wire.MAX_BYTES))
a, b = socket.socketpair()
with a, b:
    a.sendall(struct.pack('!I', wire.MAX_HEADER + 1))
    reject('oversized header', lambda: wire.receive(b))

log['synthetic_profile_checks'] = []
for mode in ('rgb', 'proprio', 'state'):
    v = mode == 'rgb'
    mock = dataclasses.replace(port, profile=mode, cameras=port.cameras if v else [])
    q = contract.public(mock)
    cfg = dict(match=contract.signature(q))
    fields = {'instruction', 'time_s'}
    if v:
        fields |= {'exposure_s', 'images'}
        cfg['width'] = 320
    else:
        fields |= contract.PROPRIO
    x = {k: raw[k] for k in fields}
    if mode == 'state':
        reject('state without opt in', lambda: contract.match(q, cfg), ValueError, 'allow_state')
        cfg['allow_state'] = True
        x.update(plug=np.zeros(7), socket=np.zeros(7))
    reject(mode + ' reward', lambda: contract.packet(q, 320, dict(x, reward=np.zeros(1)), None))
    if v:
        reject('RGB with joints', lambda: contract.packet(q, 320, dict(x, q=raw['q']), None))
    with policy('digest', mock, cfg) as (p, skills):
        p.reset()
        req = p.act(x)
        check(req.instruction == '1/' + fingerprint(x), 'profile fields changed')
        skills[req.name].act(dict(x, subtask=req.instruction))
        log['synthetic_profile_checks'].append(mode)


# Deliberately synthetic fixtures, with distinct colors to catch left/right swaps.
task = 'electronics.ffc.flip_lock/v2'
mounts = ['head', 'left_wrist', 'right_wrist']
dual = registered("ac", task, "both", width=96)
mock_public = contract.public(dual)
dual_obs = {
    k: np.arange(n, dtype=np.float64) * 0.01
    for k, n in {
        'q': 12,
        'dq': 12,
        'tcp': 14,
        'gripper': 2,
        'target_gripper': 2,
        'finger_q': 4,
        'target_q': 12,
        'time_s': 1,
        'exposure_s': 1,
    }.items()
}
dual_obs.update(
    instruction='Synthetic packet',
    images={k: np.full((72, 96, 3), i * 80, np.uint8) for i, k in enumerate(mounts)},
)
reject(
    'single-arm grip in dual packet',
    lambda: contract.packet(mock_public, 96, dict(dual_obs, gripper=raw['gripper']), None),
)
with policy('digest', dual, dict(match=contract.signature(mock_public), width=96)) as (p, skills):
    p.reset()
    req = p.act(dual_obs)
    check(req.instruction == '1/' + fingerprint(dual_obs), 'dual packet changed')
    check(
        skills[req.name].act(dict(dual_obs, subtask=req.instruction)).shape == (14,), 'dual action shape'
    )
    log['synthetic_dual_fixture'] = {'cameras': mounts, 'action_dim': 14, 'fingerprint_match': True}


# A three-camera AC-One connector has one active action block. Swapping the
# selected arm must fail even when RGB-only observation keys are identical.
for hand, other, offset in [('left', 'right', 0), ('right', 'left', 8)]:
    name = 'industrial.rj45.port5/v1'
    one = registered("ac", name, hand, width=96)
    pp = contract.public(one)
    pair = dataclasses.replace(one, cameras=['head', hand + '_wrist'])
    check(contract.public(pair)['control_hand'] == hand, 'active pair')
    reject("wrong chain " + hand,
           lambda: contract.public(dataclasses.replace(pair, active_sides=(other,))))
    packed = dict(raw, images=dual_obs['images'])
    contract.packet(pp, 96, packed, None)
    with policy('digest', one, dict(match=contract.signature(pp), width=96)) as (p, skills):
        p.reset()
        req = p.act(packed)
        check(req.instruction == '1/' + fingerprint(packed), 'single-hand RGB packet changed')
        check(skills[req.name].act(dict(packed, subtask=req.instruction)).shape == (7,),
              'single-hand action width')
    reject('swapped ' + hand + ' joints',
           lambda: contract.public(dataclasses.replace(one, control_hand=other)))
    for mode in ('rgb', 'rgb_proprio', 'proprio'):
        active = one if mode == 'rgb_proprio' else dataclasses.replace(
            one, profile=mode, cameras=mounts if mode == 'rgb' else [])
        pp = contract.public(active)
        cfg = dict(match=dict(contract.signature(pp), control_hand=other), width=96)
        reject('wrong hand for ' + hand + ' ' + mode, lambda: contract.match(pp, cfg),
               ValueError, 'model mismatch: control_hand')


def invalid(mode):
    if mode == 'timeout':
        settings = {'timeout_s': 0.25}
    elif mode == 'slow_start':
        settings = {'startup_s': 0.5}
    else:
        settings = {}
    with policy(mode, opts=settings) as (p, skills):
        h = Harness(Saved(), p, skills)
        h.reset(0)
        h.predict()


for mode, part in (
    ('nan', 'bounds'),
    ('over', 'bounds'),
    ('short', 'dimension'),
    ('oversize', 'chunk'),
    ('unknown', 'skill'),
    ('nested', 'recursive'),
    ('toofew', 'chunk'),
):
    reject(mode, lambda: invalid(mode), ValueError, part)
for mode in ('timeout', 'slow_start', 'crash', 'exit'):
    reject(
        mode,
        lambda: invalid(mode),
        TimeoutError if 'time' in mode or 'slow' in mode else (EOFError, ConnectionResetError),
    )

log['rejections'] = len(log['denied'])
log['status'] = 'ok'
print(json.dumps(log, indent=2))
