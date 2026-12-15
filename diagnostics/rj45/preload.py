"""Fixed, privileged-geometry development reference for the RJ45 station.

Explore the effect of lateral wrist preload and insertion rate near the detent.
Native scoring, actuators, cable, geometry and time step stay unchanged. Prefix
snapshots are diagnostic only. Task results come from fresh feed trajectories.
"""

from pathlib import Path
import argparse
import hashlib
import time
import json
from dataclasses import replace
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot
import precisionbench as pb
from precisionbench.core import hash_array
from precisionbench.fixture_test import Tape
from ethernet.seeds import packet, STATE
from ethernet.press import smooth


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def save(p, record):
    with p.open('x') as f:
        json.dump(record, f, allow_nan=False, indent=1)


def load(root):
    report = read(root / 'summary.json')
    assert sha(root / 'public.npz') == report['sha']
    with np.load(root / 'public.npz', allow_pickle=False) as a:
        ref = a['actions']
        base = json.loads(str(a['report']))
    assert base['action_sha256'] == hash_array(ref) and not base['metrics']['strict']
    plan = read(root / 'plan.json')
    assert base['config'] == plan['config']
    controls = plan['config']['protocol']
    controls['cameras'] = tuple(controls['cameras'])
    assert controls['command'] == 'pose_base' and controls['start'] == 'feed' and controls['hz'] == 50
    env = pb.make(plan['config']['task'], pb.ProtocolSpec(**controls), **plan['config']['options'])
    phases = {name: (i, j) for name, i, j in plan['events']}
    return env, plan, ref, phases, base


def path(ref, phases, c, v):
    # Preserve the grasp at the boot. Shift the wrist in the direction of the contact springs.
    y, yaw, n, z, pitch, roll, fraction, extra, settle = v[:9]
    assert 6 <= n <= 80 and 0.05 <= fraction <= 2 and 0 <= settle <= 20
    k, end = phases['seat']
    first = phases['engage'][0]
    assert np.all(ref[k:end, 3:] == ref[k - 1, 3:])
    more = np.repeat(ref[k - 1][None], n, axis=0)
    d = ref[end - 1, :3] - ref[k - 1, :3]
    more[:, :3] += smooth(np.arange(1, n + 1) / n)[:, None] * (d + 0.001 * c.U * extra)
    a = np.r_[ref[:k], more, np.repeat(more[-1:], settle, axis=0), ref[end:]]
    a[k + n + settle :, :3] += 0.001 * c.U * extra
    count = len(a) - first
    progress = smooth(np.minimum(1.0, np.arange(1, count + 1) / (k - first + fraction * n)))
    a[first:, :3] += 0.001 * progress[:, None] * (c.V * y + np.array([0.0, 0.0, z]))
    if yaw or pitch or roll:
        turning = Rot.from_rotvec(progress[:, None] * (c.H @ np.array([roll, pitch, yaw])), degrees=True)
        a[first:, 3:7] = (turning * Rot.from_quat(a[first:, 3:7])).as_quat()
    if len(v) > 9:
        # Optional wrist adjustment, specified relative to the onset of seating.
        for t0, width, dy, dz, da, dx, dp, dr in v[9:]:
            begin = k + t0
            assert width > 0 and first <= begin < k + n
            relative = smooth(np.minimum(1.0, np.arange(1, len(a) - begin + 1) / width))
            a[begin:, :3] += 0.001 * relative[:, None] * (c.H @ np.array([dx, dy, dz]))
            if da or dp or dr:
                turn = Rot.from_rotvec(relative[:, None] * (c.H @ np.array([dr, dp, da])), degrees=True)
                a[begin:, 3:7] = (turn * Rot.from_quat(a[begin:, 3:7])).as_quat()
    assert np.array_equal(ref[:first], a[:first])
    return a, first, k + n + 1


def resetstate(e, bank, idx):
    s = e.s
    mj.mj_setState(s.m, s.d, bank['state'], STATE)
    s.q = bank['q'].copy()
    s.tip = bank['tip'].copy()
    s.att = bank['att'].copy()
    s.g = float(bank['gap'])
    e.idx = idx
    e.fault = ''
    s.meter.parts = []
    s.seq = []
    e.journal = []
    e.ended = False
    assert np.array_equal(packet(s.a), bank['state'])


def summary(x, dt):
    live = (x[:, 1] >= 0.0) & (x[:, 1] < 11.65)
    low = np.min(x[:, 15:17], axis=1)
    bad = live & (low <= 0.01)
    loss = x[bad]
    return dict(
        depth=float(x[-1, 1]),
        tip=list(map(float, x[-1, 1:5])),
        n=int(live.sum()),
        lost=int(bad.sum()),
        lost_ms=dt * 1000.0 * int(bad.sum()),
        loss_by_finger=np.sum(loss[:, 15:17] <= 0.01, axis=0).tolist(),
        onset=float(loss[:, 1].min()) if len(loss) else None,
        last=float(loss[:, 1].max()) if len(loss) else None,
        min_grip=float(low[live].min()) if live.any() else None,
        jaw_peak=x[:, 15:17].max(axis=0).tolist(),
        peak=float(x[:, 21].max()),
        mate=float(x[:, 24].max()),
        iterations=int(x[:, 29].max()),
        latch=float(np.min(x[:, 4])),
        bad_contact=float(x[:, 17:20].max()),
    )


def develop(args):
    root = args.root
    dest = args.out
    dest.mkdir(exist_ok=False, parents=True)
    t = time.perf_counter()
    e, plan, ref, phases, base = load(root)
    try:
        j = phases['engage'][0]
        e.reset(seed=plan['seed'])
        s = e.s
        dt = s.m.opt.timestep
        block = round(0.02 / dt)
        if not args.start:
            for a in ref[:j]:
                e.step(a)
            assert not e.fault
            with np.load(root / 'witness.npz', allow_pickle=False) as z:
                prefix = z['raw'][: j * block]
                np.testing.assert_array_equal(s.meter.signal(), prefix)
            np.savez(
                dest / 'prefix.npz',
                state=packet(s.a),
                q=s.q,
                tip=s.tip,
                att=s.att,
                gap=s.g,
                idx=j,
                delay=dt,
                build=sha(Path('workcell.json')),
                archive=sha(root / 'public.npz'),
                elapsed=s.d.time,
            )
            start = dest / 'prefix.npz'
        else:
            start = args.start
        with np.load(start, allow_pickle=False) as z:
            bank = {k: z[k] for k in z.files}
        assert int(bank['idx']) == j and float(bank['delay']) == dt
        assert str(bank['build']) == sha(Path('workcell.json')) and str(bank['archive']) == sha(
            root / 'public.npz'
        )
        trials = json.loads(args.settings)
        save(
            dest / 'plan.json',
            dict(
                settings=trials,
                prefix=sha(start),
                archive=str(bank['archive']),
                implementation=sha(Path(__file__)),
                diagnostic=True,
            ),
        )
        print('prepared prefix', root.name, j, round(time.perf_counter() - t, 2), flush=True)
        for i, v in enumerate(trials):
            a, idx, last = path(ref, phases, e.c, v)
            assert idx == j and all(e.action_space.contains(u) for u in a)
            resetstate(e, bank, j)
            for cmd in a[j:last]:
                e._public_command(cmd)
                if e.fault:
                    break
            x = s.meter.signal()
            rec = summary(x, dt)
            rec.update(
                settings=v,
                seconds=round(time.perf_counter() - t, 2),
                action=hash_array(a),
                fault=e.fault,
            )
            save(dest / f'segment{i:02}.json', rec)
            print(
                'segment',
                i,
                'lost',
                rec['lost'],
                'onset',
                rec['onset'],
                'depth',
                round(rec['depth'], 3),
                'peak',
                round(rec['peak'], 2),
                'mate',
                round(rec['mate'], 2),
                rec['fault'],
                'seconds',
                rec['seconds'],
                flush=True,
            )
            if (
                not rec['lost']
                and rec['depth'] > 11.705
                and rec['peak'] <= 40.0
                and rec['mate'] <= 20.0
                and not e.fault
            ):
                print('candidate for full feed execution', i, flush=True)
                break
    finally:
        e.close()


def execute(args):
    e, doc, ref, phases, base = load(args.root)
    try:
        seed = doc['seed']
        a, j, last = path(ref, phases, e.c, json.loads(args.settings))
        spec = e.specification()
        opts = spec['options']
        protocol = replace(e.protocol, horizon=len(a))
    finally:
        e.close()
    env = pb.make(spec['task'], protocol, **opts)
    out = args.out
    out.mkdir(exist_ok=False, parents=True)
    save(
        out / 'plan.json',
        dict(
            archive=sha(args.root / 'public.npz'),
            settings=json.loads(args.settings),
            command=hash_array(a),
            implementation=sha(Path(__file__)),
            build=sha(Path('workcell.json')),
            prefix=j,
        ),
    )
    with pb.Harness(env, Tape(a)) as h:
        outcome = h.run(seed, save=out / 'episode.npz')
        summary0 = outcome['metrics']
        s = env.s
        x = s.meter.signal()
        np.savez_compressed(
            out / 'witness.npz', raw=x, q=[q[2] for q in s.seq], ctrl=[q[4] for q in s.seq]
        )
        assert outcome['action_sha256'] == hash_array(a[: outcome['steps']])
        save(out / 'report.json', outcome)
        print(
            'feed verdict',
            summary0['strict'],
            summary0.get('detail', {}).get('checks'),
            summary(x, s.m.opt.timestep),
        )


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('assertions required')
    p = argparse.ArgumentParser()
    p.add_argument('mode', choices=['window', 'feed'])
    p.add_argument('root', type=Path)
    p.add_argument('out', type=Path)
    p.add_argument('settings')
    p.add_argument('--start', type=Path)
    args = p.parse_args()
    if args.mode == 'feed':
        execute(args)
    else:
        develop(args)
