"""Read the one-shot RJ45 engineering demonstration offline. No simulator or controller needed."""

from pathlib import Path
import argparse
import json
import hashlib
import numpy as np


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def digest(arr):
    a = np.ascontiguousarray(arr)
    h = hashlib.sha256(str((a.shape, a.dtype.str)).encode())
    h.update(a.tobytes())
    return h.hexdigest()


def check(cond, field):
    if not cond:
        raise ValueError(field)


def read(p):
    return json.loads(p.read_bytes())


def verify(root):
    manifest = read(root / 'hashes.json')
    check(
        set(manifest)
        == {'episode.npz', 'report.json', 'commands.npy', 'witness.npz', 'plan.json', 'started.json'},
        'manifest files',
    )
    for name, want in manifest.items():
        check(sha(root / name) == want, 'digest ' + name)
    plan = read(root / 'plan.json')
    check(
        manifest['plan.json']
        == read(root / 'started.json')['plan']
        == '2bc21809c5a451413e66e3ddbe2f2ec5702794d212b7c346ea24fa711e9ba0ed',
        'locked plan',
    )
    intended = np.load(root / 'commands.npy', allow_pickle=False)
    check(plan['action_sha256'] == digest(intended), 'intended commands')
    report = read(root / 'report.json')
    n = report['steps']
    with np.load(root / 'episode.npz', allow_pickle=False) as f:
        u = f['actions']
        check(json.loads(str(f['report'])) == report, 'native report')
        check(
            np.array_equal(u, intended[:n]) and digest(u) == report['action_sha256'], 'executed commands'
        )
        obs = f['observations'].tolist()
        check(
            len(obs) == n + 1
            and hashlib.sha256(json.dumps(obs).encode()).hexdigest() == report['observation_chain'],
            'observation sequence',
        )
        check(f['rewards'].shape == (n,), 'step rewards')
        reward = float(f['rewards'][-1])
    m = report['metrics']
    c = report['config']
    check(c == plan['config'] and report['seed'] == plan['seed'], 'task or seed')
    check(
        c['options'] == dict(arm='ac', precision='full', layout='fixture')
        and c['protocol']['start'] == 'feed',
        'scene',
    )
    check(n == len(intended) or bool(m['fault']), 'early stop')
    with np.load(root / 'witness.npz', allow_pickle=False) as f:
        z = f['raw']
        times = f['t']
    dt = 25 / 1e6
    if not m['fault']:
        check(z.shape == (800 * n, 32) and times.shape == (4 * n + 1,), 'trace length')
    check(
        np.isfinite(z).all() and np.max(np.abs(z[:, 0] - np.arange(len(z)) * dt)) < 1.0e-8,
        'witness clock',
    )
    live = (z[:, 1] >= 0) & (z[:, 1] < 11.65)
    grip = z[:, 15:17]
    lost = live & (grip.min(1) <= 0.01)
    pairs = np.diff(np.r_[False, lost, False].astype(np.int8))
    intervals = [
        [int(i), int(j)] for i, j in zip(np.flatnonzero(pairs == 1), np.flatnonzero(pairs == -1))
    ]
    sections = m.get('detail', {}).get('checks', {})
    value = None
    if live.any():
        value = float(grip[live].min())
    if sections:
        check(
            set(sections) == {'control', 'pins', 'lock', 'released', 'free', 'quality', 'pull'},
            'seven checks',
        )
        check(sections['control'] == bool(live.any() and not lost.any()), 'grip verdict')
        check(value == m['detail']['min_grip'], 'minimum contact')
        check(sections['pins'] == bool(z[-4000:, 5:13].min() > 0.01 and z[:, 13].max() <= 0.01), 'pins')
        check(all(sections.values()) == m['strict'] == m['detail']['passed'], 'strict decision')
        check(
            all(v for k, v in sections.items() if k != 'control') == m['inserted_and_retained'],
            'end state decision',
        )
    else:
        check(not m['strict'], 'no pull, no strict pass')
    return dict(
        registered_split=False,
        learned=False,
        source='single fixed AC-One original fixture',
        feed_lift=m['feed_lift'],
        strict=m['strict'],
        retained=m['inserted_and_retained'],
        fault=m['fault'],
        commands=n,
        sim_seconds=m['elapsed_s'],
        step_us=25,
        physics_steps=len(z),
        reward=reward,
        insertion_steps=int(live.sum()),
        minimum_normal_N=value,
        loss_steps=int(lost.sum()),
        loss_ms=float(lost.sum() * 0.025),
        loss_per_finger=(grip[live] <= 0.01).sum(0).tolist(),
        first_loss_depth_mm=float(z[lost, 1][0]) if lost.any() else None,
        last_loss_depth_mm=float(z[lost, 1][-1]) if lost.any() else None,
        release_depth_mm=m['final_pose_mm_deg'][0] if 'final_pose_mm_deg' in m else None,
        checks=sections,
        native_pull_min_mm=m.get('detail', {}).get('pull_x'),
        loss_runs=len(intervals),
        loss_intervals_start_inclusive_end_exclusive=intervals,
    )


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', nargs='?', type=Path, default=Path(__file__).resolve().parent)
    print(json.dumps(verify(parser.parse_args().folder), allow_nan=False, indent=2))
