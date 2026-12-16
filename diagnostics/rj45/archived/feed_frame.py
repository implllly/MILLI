"""Render one recorded wrist view from the mounted camera, without replaying a policy."""

from pathlib import Path
import sys
import json
import numpy as np
from read_feed import verify, digest, sha


def main(root):
    sys.path.insert(0, str(Path.cwd()))
    from ethernet.export import Frame
    from precisionbench.ethernet import Cell, nominal

    outcome = verify(root)
    info = json.loads((root / 'plan.json').read_bytes())
    assert sha(Path('workcell.json')) == info['build']
    a = Cell(nominal(**info['config']['options'], seed=info['seed']))
    with np.load(root / 'witness.npz', allow_pickle=False) as f:
        part, q, t = f['pose'], f['q'], f['t']
    target = outcome['first_loss_depth_mm']
    if target is None:
        candidates = np.where((part[:, 0] > 11.705) & (np.arange(len(t)) < 4 * 244))[0]
        i = int(candidates[-1]) if len(candidates) else int(part[:, 0].argmax())
    else:
        onset = outcome['loss_intervals_start_inclusive_end_exclusive'][0][0] * 25.0e-6
        i = int(np.argmin(abs(t - onset)))
    print('frame', i, float(t[i]), part[i].round(5).tolist(), flush=True)
    cam = Frame(a, 1024, 16, 2)
    try:
        path = root / 'wrist.png'
        assert not path.exists()
        meta = cam.capture(q[i], 'right_wrist', path)
        assert meta['sha256'] == sha(path)
        meta.update(
            q_sha256=digest(q[i]),
            frame=i,
            seconds_from_reset=float(t[i]),
            part_mm_deg=part[i].tolist(),
            first_loss_nearby=target is not None,
            source=sha(root / 'witness.npz'),
            script_sha256=sha(Path(__file__)),
        )
        with (root / 'wrist.json').open('x') as f:
            json.dump(meta, f, indent=1, allow_nan=False)
        print('saved', meta['parent'], meta['camera'], meta['sha256'])
    finally:
        cam.close()


if __name__ == '__main__':
    main(Path(sys.argv[1]))
