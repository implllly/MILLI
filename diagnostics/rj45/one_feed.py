"""One fixed engineering example in the original AC-One fixture, separate from the scored jitter split.
Inputs from S01 and D02.06. The native environment, timestep, command bounds and seven tests are unchanged.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

HERE = Path(__file__).resolve().parent
BUILD = '66a3bdee43a6bea00d2e7b9bb9d897c8b6d6614ac0a0ea6286c504ef55efbc57'
OLD = '37104cdf599359907cc4d1aa9bd81bba2c0f8c5547d006ae10150fc6b51d4a0e'
HAND = '42649c98f8cdd912e7bb06795f8b44f2626b0a5f1c1b7c5c020d4106b328f8ef'


def sha(f):
    if sys.platform == 'win32' and str(f).endswith('.so'):
        f = Path(f).with_suffix('.dll')
    return hashlib.sha256(Path(f).read_bytes()).hexdigest()


def store(path, data):
    with path.open('x', encoding='utf-8') as f:
        json.dump(data, f, allow_nan=False, ensure_ascii=False, indent=2)
        f.write('\n')


def retime(a, k):
    """Stretch seven 20 ms references into 28. No new Cartesian waypoints."""
    # Integral of the quintic velocity blend. Initial and exit speed 1, mid speed 1/8.
    s = np.arange(5) / 4
    ramp = 4 * (s - 7 / 8 * s**4 * (2.5 - 3 * s + s * s))
    mid = ramp[-1] + np.arange(1, 21) / 8
    tau = np.r_[ramp, mid, 7 - ramp[-2::-1]]
    assert tau[0] == 0 and tau[-1] == 7 and (np.diff(tau) > 0).all() and len(tau) == 29
    # k denotes the first seating command. Source times 13 and 20 are 1-based within that stage.
    first = k + 13 - 1
    stop = first + 7
    old = a[first : stop + 1]
    assert np.all(old[:, -1] == 0)
    keys = np.arange(8)
    orient = Slerp(keys, Rotation.from_quat(old[:, 3:7]))
    xyz = np.stack([np.interp(tau, keys, x) for x in old[:, :3].T], axis=1)
    portion = np.c_[xyz, orient(tau).as_quat(), np.zeros(len(tau))]
    fixed = np.concatenate((a[: first + 1], portion[1:-1], a[stop:]))
    assert np.array_equal(a[: first + 1], fixed[: first + 1]) and np.array_equal(
        a[stop:], fixed[stop + 21 :]
    )
    assert len(fixed) == len(a) + 21 and np.allclose(np.linalg.norm(fixed[:, 3:7], axis=1), 1.0)
    return fixed, dict(
        start_index=first,
        source_end_index=stop,
        end_index=stop + 21,
        source_fractional_index=(tau + first).tolist(),
    )


def prepare(origin, boot, out):
    from precisionbench.core import hash_array
    from precisionbench.ethernet import nominal
    from preload import path

    out.mkdir(mode=0o700, exist_ok=False)
    assert sha(origin / 'public.npz') == OLD and sha(boot) == HAND
    meta = json.loads((origin / 'plan.json').read_bytes())
    with np.load(origin / 'public.npz', allow_pickle=False) as arch:
        a = arch['actions']
        prior = json.loads(str(arch['report']))
    assert hash_array(a) == prior['action_sha256'] and meta['config'] == prior['config']
    assert meta['seed'] == prior['seed'] == 305003 and not prior['metrics']['strict']
    cfg = prior['config']
    assert cfg['options'] == dict(arm='ac', precision='full', layout='fixture')
    p = cfg['protocol']
    assert (
        p['hz'] == 50
        and p['start'] == 'feed'
        and p['command'] == 'pose_base'
        and p['observation'] == 'proprio'
    )
    c = nominal(**cfg['options'], seed=prior['seed'])
    phases = {name: (i, j) for name, i, j in meta['events']}
    rec = json.loads(boot.read_bytes())
    base, j, _ = path(a, phases, c, rec['settings'])
    assert rec['action'] == hash_array(base) and rec['lost'] == 7 and j == 173
    fixed, timing = retime(base, phases['seat'][0])
    assert len(fixed) == 307 and np.array_equal(a[:j], fixed[:j]) and len(fixed) < p['hz'] * 15
    p['horizon'] = len(fixed)
    plan = dict(
        build=BUILD,
        procedure=sha(__file__),
        source=OLD,
        diagnostic_settings_sha256=HAND,
        unretimed_action_sha256=hash_array(base),
        action_sha256=hash_array(fixed),
        seed=prior['seed'],
        config=cfg,
        timing=timing,
        judge=sha('ethernet/cert.py'),
        observer=sha('experiments/rj45/scope.so'),
        backend=sha('precisionbench/ethernet.py'),
        label='fixed feed reference, original AC-One fixture only',
        learned=False,
        registered_split=False,
        planned=1,
        settings=rec['settings'],
    )
    np.save(out / 'commands.npy', fixed, allow_pickle=False)
    store(out / 'plan.json', plan)
    print('locked before execution', plan['action_sha256'], len(fixed))


def execute(out):
    import precisionbench as pb
    from precisionbench.core import hash_array
    from precisionbench.fixture_test import Tape

    plan = json.loads((out / 'plan.json').read_bytes())
    cfg = plan['config']
    p = cfg['protocol']
    p['cameras'] = tuple(p['cameras'])
    a = np.load(out / 'commands.npy', allow_pickle=False)
    assert sha(__file__) == plan['procedure'] and hash_array(a) == plan['action_sha256']
    assert (
        sha('ethernet/cert.py') == plan['judge'] and sha('experiments/rj45/scope.so') == plan['observer']
    )
    assert sha('precisionbench/ethernet.py') == plan['backend'] and plan['build'] == BUILD
    env = pb.make(cfg['task'], pb.ProtocolSpec(**p), **cfg['options'])
    assert all(env.action_space.contains(u) for u in a)
    assert abs(env.a.m.opt.timestep - 2.5e-5) < 1e-15

    class Journal(Tape):
        def act(self, o):
            print(
                'command',
                self.n,
                '/',
                len(self.u),
                'time',
                round(float(o['time_s'][0]), 5),
                'wall',
                round(time.monotonic() - t0, 2),
                flush=True,
            )
            return super().act(o)

    t0 = time.monotonic()
    store(out / 'started.json', dict(plan=sha(out / 'plan.json'), pid=os.getpid()))
    with pb.Harness(env, Journal(a)) as h:
        report = h.run(plan['seed'], save=out / 'episode.npz')
        store(out / 'report.json', report)
        s = env.s
        x = s.meter.signal()
        assert hash_array(a[: h.steps]) == report['action_sha256']
        print('verdict', report['metrics'], flush=True)
        np.savez_compressed(
            out / 'witness.npz',
            raw=x,
            t=np.array([v[0] for v in s.seq]),
            q=np.stack([v[2] for v in s.seq]),
            dq=np.stack([v[3] for v in s.seq]),
            ctrl=np.stack([v[4] for v in s.seq]),
            pose=np.stack([v[8] for v in s.seq]),
        )
        store(
            out / 'hashes.json',
            {
                k: sha(out / k)
                for k in (
                    'plan.json',
                    'started.json',
                    'commands.npy',
                    'report.json',
                    'episode.npz',
                    'witness.npz',
                )
            },
        )


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('assertions required')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('op', choices=['prepare', 'execute'])
    parser.add_argument('out', type=Path)
    parser.add_argument('--origin', type=Path)
    parser.add_argument('--boot', type=Path)
    args = parser.parse_args()
    assert sha('workcell.json') == BUILD
    sys.path.insert(0, str(Path.cwd()))
    if args.op == 'prepare':
        prepare(args.origin, args.boot, args.out)
    else:
        execute(args.out)
