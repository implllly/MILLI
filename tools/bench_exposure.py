"""Compare two isolated, image-dependent MILLI runs with the same fixed seed.

    bash milli python tools/bench_exposure.py ../probe --phase baseline
    bash milli python tools/bench_exposure.py ../probe --phase demand

Use a fresh output directory per configuration. Run --phase compare to check
existing artifacts without launching either simulation. No audit time is counted.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
CAMERAS = {'head', 'left_wrist', 'right_wrist'}


def check(ok, message):
    if not ok:
        raise ValueError(message)


def run(args, task, mode):
    dest = args.out / f'{task:02d}-{mode}'
    command = ['bash', 'milli', 'run', f'base/{task:02d}-ac-n00', str(dest),
               '--frames', str(args.frames), '--agent', 'demand_probe:make', '--plugins', 'examples',
               '--record', '--observation', 'rgb_proprio', '--hz', '20', '--stride', str(args.stride),
               '--width', '320', '--samples', '4', '--render-threads', str(args.threads)]
    if mode == 'demand':
        command.append('--on-demand')
    env = dict(os.environ, MILLI_PROBE_LOG=str(dest.with_suffix('.jsonl')),
               MILLI_PROBE_INTERVAL=str(args.read_every))
    print('Running', dest.name, flush=True)
    with dest.with_suffix('.log').open('x') as log:
        subprocess.run(command, cwd=ROOT, env=env, stdout=log, check=True)
    result = json.loads((dest / 'result.json').read_bytes())
    print(dest.name, result['elapsed'], 's,', result['recording']['image_sets'], 'sets', flush=True)


def read_run(dest):
    from runner.capture import check_file
    check_file(dest)
    result = json.loads((dest / 'result.json').read_bytes())
    log = [json.loads(line) for line in dest.with_suffix('.jsonl').read_bytes().splitlines()]
    with np.load(dest / 'episode.npz', allow_pickle=False) as episode:
        report = json.loads(str(episode['report']))
        events = json.loads(str(episode['events']))
        for event in events:
            tick = event['tick']
            check(event.pop('hash') == episode['observations'][tick], 'query hash')
            event.pop('ms')  # Wall time depends on rendering.
            # Dense recordings predate delivery receipts. Validate the sparse
            # receipts against what this policy actually consumed at every call.
            if 'exposure_mode' in result:
                deliveries = event.pop('deliveries')
                check(len(deliveries) == 1 and deliveries[0]['rgb_sha256'] == log[tick]['images'],
                      f'policy camera receipts at {tick}')
    return result, report, events, log


def compare(args, task):
    import h5py
    full = args.out / f'{task:02d}-baseline'
    sparse = args.out / f'{task:02d}-demand'
    a, ra, ea, la = read_run(full)
    b, rb, eb, lb = read_run(sparse)
    n = args.frames
    check('exposure_mode' not in a and b.get('exposure_mode') == 'on-demand-v1', 'exposure mode')
    check(a['case']['key'] == f'base/{task:02d}-ac-n00', 'wrong task')
    for key in ('case', 'method', 'budget', 'control_hand', 'strict', 'failed', 'fault',
                'observed_checks', 'terminal_reward', 'recorded_seconds', 'action_sha256'):
        check(a[key] == b[key], 'result.' + key)
    for result in (a, b):
        check(result['steps'] == n, 'incomplete run')
        options = result['options']
        for k, v in dict(hz=20, stride=args.stride, horizon=n, width=320, samples=4,
                         observation='rgb_proprio', render_threads=args.threads).items():
            check(options[k] == v, 'options.' + k)
    for key in ('seed', 'steps', 'queries', 'action_sha256', 'metrics'):
        check(ra[key] == rb[key], 'report.' + key)
    check(ea == eb and len(ea) == len(la) == len(lb) == n, 'policy requests')
    for tick, (x, y) in enumerate(zip(la, lb)):
        check(x == y and x['tick'] == tick, f'policy input or command at {tick}')
        read = tick % args.read_every == 0 if args.read_every else tick % 24 in (0, 5, 7, 16)
        check(bool(x['images']) == read, f'missing read at {tick}')
    reads = [row['tick'] for row in la if row['images']]
    retained = sorted({0, n, *reads})
    sources = np.arange(n+1) // args.stride * args.stride
    with h5py.File(full / 'observations.h5') as f, h5py.File(sparse / 'observations.h5') as g:
        u, v = f['data'], g['data']
        check(set(u['observations']) == set(v['observations']), 'observation fields')
        for field in ['query_tick', 'actions', 'rewards', 'terminated', 'truncated',
                      *('observations/' + key for key in u['observations'])]:
            check(u[field].dtype == v[field].dtype and np.array_equal(u[field][:], v[field][:]), field)
        check(np.array_equal(u['query_tick'][:], np.arange(n)), 'skipped queries')
        check(np.array_equal(u['actions'][:], [r['command'] for r in la]), 'policy commands')
        check(np.array_equal(f['audit/observation_digests'][retained],
                             g['audit/observation_digests'][retained]), 'retained observation hashes')
        for data, ticks in [(u, np.arange(n+1)), (v, retained)]:
            expected, indices = np.unique(sources[ticks], return_inverse=True)
            mapping = np.full(n+1, -1)
            mapping[ticks] = indices
            check(np.array_equal(data['image_tick'][:], expected), 'exposure source ticks')
            check(np.array_equal(data['image_index'][:], mapping), 'exposure availability')
            check(set(data['images']) == CAMERAS, 'wrong cameras')
            for cam in CAMERAS:
                images = data['images'][cam]
                check(images.shape == (len(expected), 240, 320, 3) and images.dtype == np.uint8,
                      'invalid RGB stream ' + cam)
        now = u['observations/time_s'][:, 0]
        stamp = u['observations/exposure_s'][:, 0]
        check(np.array_equal(stamp, now[sources]), 'wrong exposure time')
        for i, row in enumerate(la):
            check((row['now_s'], row['exposure_s'], row['image_age_s']) ==
                  (now[i], stamp[i], now[i]-stamp[i]), f'clock at {i}')
            check(row['q_sha256'] == hashlib.sha256(u['observations/q'][i].tobytes()).hexdigest(),
                  f'joint observation at {i}')
        for tick in retained:
            for cam in CAMERAS:
                x = u['images'][cam][u['image_index'][tick]]
                y = v['images'][cam][v['image_index'][tick]]
                check(np.array_equal(x, y), f'pixels at {tick} in {cam}')
                if tick in reads:
                    check(hashlib.sha256(x.tobytes()).hexdigest() == la[tick]['images'][cam],
                          f'policy pixels at {tick} in {cam}')
        return dict(case=a['case']['key'], seed=ra['seed'], steps=n, stride=args.stride,
                    threads=args.threads, queries=len(ea), read_ticks=reads, retained_ticks=retained,
                    read_source_ticks=sources[reads].tolist(), image_age_s=(now-stamp)[reads].tolist(),
                    idle_ticks=[r['tick'] for r in la if r['idle']], action_sha256=a['action_sha256'],
                    strict=a['strict'], fault=a['fault'], baseline_s=a['elapsed'], demand_s=b['elapsed'],
                    speedup=a['elapsed']/b['elapsed'], baseline_sets=len(u['image_tick']),
                    demand_sets=len(v['image_tick']), matched_distinct_images=len(v['image_tick'])*len(CAMERAS),
                    matched_camera_reads=len(reads)*len(CAMERAS),
                    pixels_equal=True, metrics_equal=True, trajectory_equal=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--phase', choices=('both', 'baseline', 'demand', 'compare'), default='both')
    parser.add_argument('--task', type=int, choices=(1, 2))
    parser.add_argument('--frames', type=int, default=24)
    parser.add_argument('--stride', type=int, default=4)
    parser.add_argument('--threads', type=int, default=8)
    parser.add_argument('--read-every', type=int, default=0,
                        help='read once every N actions, 0 uses the delayed and repeated read test')
    args = parser.parse_args()
    if min(args.frames, args.stride, args.threads) < 1 or args.read_every < 0:
        parser.error('frames, stride and threads must be positive')
    args.out = args.out.resolve()
    args.out.mkdir(parents=True, exist_ok=True)
    tasks = (args.task,) if args.task else (1, 2)
    for mode in ('baseline', 'demand'):
        if args.phase in ('both', mode):
            for task in tasks:
                run(args, task, mode)
    if args.phase != 'baseline':
        rows = [compare(args, task) for task in tasks]
        output = json.dumps(rows, indent=2, allow_nan=False)
        (args.out / 'comparison.json').write_text(output + '\n', encoding='utf-8')
        print(output)


if __name__ == '__main__':
    main()
