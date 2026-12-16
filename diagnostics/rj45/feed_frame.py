"""Re-render the archived pose immediately before loss of finger contact.

    bash milli python diagnostics/rj45/feed_frame.py diagnostics/rj45 --out runs/feed-views

No policy is loaded and the recorded joints, plug and cable remain unchanged.
"""
import argparse
from pathlib import Path
import json

import numpy as np

from milli_sim import session
from read_feed import verify, digest, sha


def render(root, output, requested):
    from ethernet.export import Frame
    from precisionbench.ethernet import Cell, nominal
    from robot_views import AC_VIEWS

    names = AC_VIEWS if requested == 'all' else (requested,)
    if set(names) - set(AC_VIEWS):
        raise ValueError('Select a mounted sensor')
    outcome = verify(root)
    info = json.loads((root / 'plan.json').read_bytes())
    assert sha(Path('workcell.json')) == info['build']
    cell = Cell(nominal(**info['config']['options'], seed=info['seed']))
    with np.load(root / 'witness.npz', allow_pickle=False) as f:
        part, q, t = f['pose'], f['q'], f['t']
    intervals = outcome['loss_intervals_start_inclusive_end_exclusive']
    if not intervals:
        raise ValueError('The supplied diagnostic has no loss of contact')
    onset = intervals[0][0] * 25.0e-6
    i = int(np.flatnonzero(t <= onset)[-1])
    source = sha(root / 'witness.npz')
    pose = digest(q[i])
    old = json.loads((root / 'wrist.json').read_bytes())
    assert (source, pose, i) == (old['source'], old['q_sha256'], old['frame'])
    print('frame', i, float(t[i]), part[i].round(5).tolist(), flush=True)
    output.mkdir(parents=True, exist_ok=False)
    cam = Frame(cell, 1024, 16, 2)
    try:
        for name in names:
            path = output / (name + '.png')
            meta = cam.capture(q[i], name, path)
            assert meta['sha256'] == sha(path) and meta['camera'] == name
            meta.update(q_sha256=pose, frame=i, seconds_from_reset=float(t[i]),
                        part_mm_deg=part[i].tolist(), first_loss_nearby=True,
                        source=source, script_sha256=sha(Path(__file__)))
            with path.with_suffix('.json').open('x', encoding='utf-8') as f:
                json.dump(meta, f, indent=2, allow_nan=False)
            print(name, meta['parent'], meta['sha256'], flush=True)
    finally:
        cam.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--camera', choices=('all', 'head', 'left_wrist', 'right_wrist'),
                        default='all')
    args = parser.parse_args()
    root = args.recording.resolve()
    output = args.out.resolve() if args.out else root / 'mounted'
    with session():
        render(root, output, args.camera)


if __name__ == '__main__':
    main()
