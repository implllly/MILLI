"""Read coincident qpos/contact samples in S03 and S06 only, without integrating.
Run in the Workcell tree. Arguments are the suite/rj archival directory and an unused JSON output.
The two archived trajectories differ from the separate one-shot AC-One episode.
Gap values come only from enabled collision shapes. No display meshes enter the query.
"""

import hashlib
import sys
import json
from pathlib import Path
import numpy as np
import mujoco as mj

sys.path.insert(0, str(Path.cwd()))
from precisionbench.ethernet import nominal
from ethernet.cell import Cell
from ethernet.cert import Scope

folder = Path(sys.argv[1])
result = []
for tag in ('S03', 'S06'):
    root = folder / tag
    plan = json.loads((root / 'plan.json').read_bytes())
    meta = json.loads((root / 'summary.json').read_bytes())
    assert hashlib.sha256((root / 'public.npz').read_bytes()).hexdigest() == meta['sha']
    with np.load(root / 'witness.npz', allow_pickle=False) as f:
        poses = f['q']
        raw = f['raw']
        t = f['t']
    a = Cell(nominal(**plan['config']['options'], seed=meta['seed']))
    m, d = a.m, a.d
    tags = Scope(a).map
    idx = np.rint(t[:-1] / m.opt.timestep).astype(int)
    y = raw[idx]
    exact = (0 <= y[:, 1]) & (y[:, 1] < 11.65) & (y[:, 15:17].min(axis=1) <= 0.01)
    for i in np.flatnonzero(exact):
        z = y[i]
        d.qpos[:] = poses[i]
        mj.mj_fwdPosition(m, d)
        err = abs(a.pose()[:3] - z[1:4]).max()
        assert err < 1e-8 and abs(t[i] - z[0]) < 1e-7
        assert d.ncon == z[31], (tag, i, d.ncon, z[31])
        peak = max(-d.contact.dist * 1e6)
        assert abs(peak - z[21]) < 1e-6, (tag, i, peak, z[21])
        print('match', tag, i, idx[i], t[i], err, d.ncon, peak)
        for finger in [1, 2]:
            ids = a.r.pads[tags[a.r.pads] == finger]
            pairs = [(g, h) for g in ids for h in np.flatnonzero(tags == 33)]
            near = min((mj.mj_geomDistance(m, d, g, h, 0.003, None), g, h) for g, h in pairs)
            c = [v for v in d.contact if sorted(tags[v.geom]) == [finger, 33]]
            n = len(c)
            delta = min((v.dist for v in c), default=near[0]) * 1e6
            rec = dict(
                tag=tag,
                frame=int(i),
                tick=int(idx[i]),
                time=float(t[i]),
                depth=float(z[1]),
                finger=finger,
                n=n,
                gap_um=delta,
                force_n=float(z[14 + finger]),
                all_pairs=int(d.ncon),
                coord_error_mm=float(err),
            )
            print(
                finger,
                n,
                'contact',
                round(delta, 3),
                'signed',
                round(near[0] * 1e6, 3),
                'force',
                round(rec['force_n'], 5),
                'pair',
                near[1:],
            )
            result.append(rec)
with Path(sys.argv[2]).open('x') as f:
    json.dump(result, f, indent=1)
