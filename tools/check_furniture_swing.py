"""Check real, moving wood and hinge shells against the opposing substrate.

Reads product_layout NPZs and JSON in MODELS/cabinet and MODELS/chest.
Needs the optional manifold3d wheel. Moving rotors, keys, sliding latches
and loose contents are outside this discrete test. See product_turn.py for
the complementary contact-driven trial of the two latch mechanisms.
"""

import argparse
import json
from pathlib import Path

import manifold3d as mf
import numpy as np
from scipy.spatial.transform import Rotation


def probe(root, dest, n):
    d = root / n
    data = json.loads((d / "release-17.json").read_bytes())
    about = np.array(data["dimensions"]["hinge_at"])
    cab = n == "cabinet"
    axis = "z" if cab else "y"
    moving = "lock" if cab else "lid"
    fixed = "cabinet" if cab else "lock"
    items = data["items"]
    cache = {}

    def solid(i):
        if i not in cache:
            v, f = parts[i]
            o = mf.Manifold(mf.Mesh64(vert_properties=v, tri_verts=f))
            if o.status() != mf.Error.NoError:
                raise ValueError((n, i, items[i], o.status()))
            cache[i] = o
        return cache[i]

    with np.load(d / "parts-17.npz") as bank:
        parts = [
            (bank[f"v{i}"].astype("float64"), bank[f"f{i}"].astype("uint64"))
            for i in range(len(items))
        ]
    moving_ids = [i for i, r in enumerate(items) if r[0] == moving]
    fixed_ids = [i for i, r in enumerate(items) if r[0] == fixed]
    for i in moving_ids + fixed_ids:
        solid(i)
    L = np.array([parts[i][0].min(0) for i in fixed_ids])
    H = np.array([parts[i][0].max(0) for i in fixed_ids])
    results = {}
    count = 0
    anchors = np.array(
        [0.0, 0.05, 0.125, 0.25, 0.5, 1.0, 5.0, 40.0, np.rad2deg(1.41 if cab else 1.702)]
    )
    angles = np.unique(np.r_[anchors, np.arange(2, anchors[-1], 2)])
    for angle in angles:
        R = Rotation.from_euler(axis, angle, degrees=True).as_matrix()
        T = np.column_stack([R, about - R @ about])
        for i in moving_ids:
            a = (parts[i][0] - about) @ R.T + about
            lo, hi = a.min(0), a.max(0)
            for j in np.where(np.min(np.minimum(H, hi) - np.maximum(L, lo), axis=1) > 1.0e-5)[0]:
                f = fixed_ids[j]
                count += 1
                collision = solid(i).transform(T) ^ solid(f)
                vol = collision.volume()
                assert collision.status() == mf.Error.NoError
                if abs(vol) > 1.0e-5:
                    label = str(i) + " " + items[i][1] + " / " + str(f) + " " + items[f][1]
                    record = results.setdefault(label, dict(first=angle, max_mm3=0))
                    if abs(vol) > record["max_mm3"]:
                        record.update(max_mm3=abs(vol), worst=angle)
    print(n, len(angles), count, len(results), list(results.items())[:6], flush=True)
    (dest / (n + "-swing.json")).write_text(
        json.dumps(dict(degrees=list(angles), tests=count, overlaps=results), indent=2)
    )
    return not results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", type=Path)
    parser.add_argument("dest", type=Path)
    args = parser.parse_args()
    args.dest.mkdir(exist_ok=True, parents=True)
    if not all([probe(args.models, args.dest, n) for n in ("chest", "cabinet")]):
        raise SystemExit("Moving shell intersects its surround")


if __name__ == "__main__":
    main()
