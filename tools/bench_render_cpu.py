"""Diagnostic benchmark for fixed AC-One RGB episodes. Run with bash milli python."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
from unittest.mock import patch


def measure(task, threads, dest):
    """Observe existing renderer replies without changing the job or any image."""
    from runner import milli
    original = milli.init
    replies = []
    affinity = []

    def prepare(*args):
        workcell = original(*args)
        if task == 1:
            from ethernet.export import Frame as Camera
        else:
            from usbbay.inspect_cell import Rack as Camera
        read = Camera.read

        def observe(camera, kind):
            reply = read(camera, kind)
            if kind == 'FRAME':
                if not replies and hasattr(os, 'sched_getaffinity'):
                    affinity.extend(sorted(os.sched_getaffinity(camera.proc.pid)))
                replies.append([reply['seq'], reply['seconds']])
            return reply

        stack.enter_context(patch.object(Camera, 'read', observe))
        return workcell

    from contextlib import ExitStack
    argv = ['milli', 'run', f'base/{task:02d}-ac-n00', str(dest), '--agent', 'hold',
            '--frames', '24', '--record', '--observation', 'rgb_proprio', '--stride', '4',
            '--hz', '20', '--width', '320', '--samples', '4', '--render-threads', str(threads)]
    with ExitStack() as stack, patch.object(milli, 'init', prepare), patch.object(sys, 'argv', argv):
        milli.main()
    if len(replies) != 21 or any(b[0] != a[0]+1 for a, b in zip(replies, replies[1:])):
        raise RuntimeError(f'Expected 21 sequential worker replies, got {replies!r}')
    measured = dict(cpus=affinity, frame_s=[row[1] for row in replies])
    (dest/'timing.json').write_text(json.dumps(measured, indent=2)+'\n', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--task', type=int, choices=(1, 2), default=1)
    parser.add_argument('--threads', type=int, nargs='+', default=[1, 2, 4, 8])
    parser.add_argument('--cpus', help='ordered Linux CPU IDs, one logical CPU per physical core')
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--measure', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    root = args.out.resolve()
    if args.measure:
        return measure(args.task, args.threads[0], root)
    if args.repeat < 1 or any(not 1 <= n <= 64 for n in args.threads) or 1 not in args.threads:
        parser.error('use positive repeats, 1 to 64 threads and include a 1-thread reference')
    if len(set(args.threads)) != len(args.threads):
        parser.error('duplicate thread count')
    cpus = [int(x) for x in args.cpus.split(',')] if args.cpus else []
    if cpus and (len(set(cpus)) != len(cpus) or len(cpus) < max(args.threads)
                 or not hasattr(os, 'sched_getaffinity') or not set(cpus) <= os.sched_getaffinity(0)):
        parser.error('supply distinct available Linux CPUs for all requested workers')
    root.mkdir(parents=True, exist_ok=False)
    for repeat in range(args.repeat):
        for n in (args.threads if repeat % 2 == 0 else reversed(args.threads)):
            dest = root/f'r{repeat+1}-t{n}'
            env = os.environ.copy()
            if cpus:
                env['MILLI_RENDER_CPUS'] = ','.join(map(str, cpus[:n]))
            print(f'Running task {args.task}, pass {repeat+1}, {n} threads', flush=True)
            with dest.with_suffix('.log').open('x') as log:
                subprocess.run([sys.executable, str(Path(__file__).resolve()), str(dest), '--task',
                                str(args.task), '--threads', str(n), '--measure'],
                               stdout=log, env=env, check=True)
            timing = json.loads((dest/'timing.json').read_bytes())
            if cpus and sorted(cpus[:n]) != timing['cpus']:
                raise RuntimeError(f'Unexpected worker affinity: {timing}')
            print(dest.name, timing, flush=True)
    summarize(root)


def summarize(root):
    import h5py
    import numpy as np
    baseline = root/'r1-t1'
    reference = json.loads((baseline/'result.json').read_bytes())
    rows = []
    with h5py.File(baseline/'observations.h5', 'r') as ref:
        for dest in sorted(root.glob('r*-t*')):
            if not dest.is_dir():
                continue
            case = json.loads((dest/'result.json').read_bytes())
            timing = json.loads((dest/'timing.json').read_bytes())
            frames = timing['frame_s']
            row = dict(run=dest.name, threads=case['options']['render_threads'], cpus=timing['cpus'],
                       elapsed_s=case['elapsed'], render_s=sum(frames), first_group_s=sum(frames[:3]),
                       warm_group_s=statistics.mean(frames[3:])*3, frame_s=frames,
                       sha256={}, differing_channels=0, max_abs=0)
            for key in ('action_sha256', 'observation_chain', 'strict', 'failed', 'fault'):
                row[key] = case[key]
                if case[key] != reference[key]:
                    row.setdefault('mismatches', []).append(key)
            with h5py.File(dest/'observations.h5', 'r') as src:
                assert list(src['data/image_tick']) == list(range(0, 25, 4))
                assert sorted(src['data/images']) == ['head', 'left_wrist', 'right_wrist']
                for cam, buf in src['data/images'].items():
                    data = buf[:]
                    assert data.shape == (7, 240, 320, 3) and data.dtype == np.uint8
                    diff = np.abs(data.astype('i2') - ref['data/images'][cam][:])
                    row['sha256'][cam] = [hashlib.sha256(im.tobytes()).hexdigest() for im in data]
                    row['differing_channels'] += int(np.count_nonzero(diff))
                    row['max_abs'] = max(row['max_abs'], int(diff.max()))
            rows.append(row)
    (root/'comparison.json').write_text(json.dumps(rows, indent=2)+'\n', encoding='utf-8')
    if not rows or any(r['differing_channels'] or r.get('mismatches') for r in rows):
        raise RuntimeError('Inconsistent observations or trajectory. See comparison.json')


if __name__ == '__main__':
    main()
