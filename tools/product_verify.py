"""Optional independent triangle checks on sampled inspection poses (manifold3d).

Intersections are computed per visible part pair after a broad-phase bounds
test. Deformable tabs have their own radial displacement. This test has no
access to a solver contact mask or to convex approximations.
"""

from pathlib import Path

import numpy as np


def check(sweep, poses):
    import manifold3d as mf
    from milli_living.modelkit import rot

    result = []
    seq = sweep.kit.surfaces
    shapes = {}

    def make(i):
        if i not in shapes:
            s = seq[i]
            mesh = mf.Mesh64(
                vert_properties=np.ascontiguousarray(s.vertices, dtype=np.float64),
                tri_verts=np.ascontiguousarray(s.faces, dtype=np.uint64),
            )
            shape = mf.Manifold(mesh)
            if shape.status() != mf.Error.NoError:
                raise RuntimeError((s.label, shape.status()))
            shapes[i] = shape
        return shapes[i]

    for pose in poses:
        x = pose["x_mm"]
        a = pose["angle"]
        offset = pose["spread_mm"]
        R = rot("x", a)
        fixed = []
        free = []
        for i, s in enumerate(seq):
            if s.body in sweep.fixed:
                goal = fixed
                p = sweep.fixed[s.body]
                q = s.vertices + p
                mat = np.column_stack((np.eye(3), p))
            elif s.body in sweep.free:
                goal = free
                z = {"tab_A": offset, "tab_B": -offset}.get(s.body, 0.0)
                p = np.array([x, 0.0, 0.0]) + R @ [0, 0, z]
                q = s.vertices @ R.T + p
                mat = np.column_stack((R, p))
            else:
                continue
            goal.append((i, q.min(0), q.max(0), mat))
        pairs = []
        for j, L, H, D in free:
            for i, lo, hi, T in fixed:
                if np.min(np.minimum(H, hi) - np.maximum(L, lo)) < 1.0e-7:
                    continue
                inside = make(i).transform(T) ^ make(j).transform(D)
                vol = inside.volume()
                if inside.status() != mf.Error.NoError:
                    raise RuntimeError((i, j, inside.status()))
                if abs(vol) > 1.0e-7:
                    pairs.append([seq[i].label, seq[j].label, float(vol)])
        result.append(dict(x_mm=x, angle=a, spread_mm=offset, volumes_mm3=pairs))
    return result


def main(caller):
    import argparse
    import json

    from milli_living.product_lab import kit_for, sweeps

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("simulation", type=Path, help="Root containing {model}/review.json")
    parser.add_argument("names", nargs="+")
    parser.add_argument(
        "--stride",
        type=int,
        default=1,
        help="Subsample using this stride; always include the last and peak-deflection samples.",
    )
    args = parser.parse_args()
    if args.simulation is not None:
        args.simulation = (caller / args.simulation).resolve()
    if args.stride < 1:
        parser.error("stride must be positive")
    exits = []
    for case in args.names:
        kit = kit_for(case)
        folder = args.simulation / case
        saved = json.loads((folder / "review.json").read_text(encoding="utf8"))
        if saved["model"] != case:
            raise ValueError("Mismatched review metadata")
        results = []
        for k, ss in zip(sweeps(kit), saved["sweeps"], strict=True):
            if ss["stage"] != k.title:
                raise ValueError("Mismatched stage")
            samples = ss["samples"]
            indices = sorted(
                set(range(0, len(samples), args.stride))
                | {
                    len(samples) - 1,
                    max(range(len(samples)), key=lambda a: samples[a]["spread_mm"]),
                }
            )
            v = check(k, [samples[i] for i in indices])
            for i, s in zip(indices, v, strict=True):
                s["pose_index"] = i
            count = sum(bool(s["volumes_mm3"]) for s in v)
            results.append(
                dict(name=case, stage=k.title, checks=len(v), interferences=count, reports=v)
            )
            print(
                case,
                k.title,
                len(v),
                count,
                next((p["volumes_mm3"][:3] for p in v if p["volumes_mm3"]), []),
                flush=True,
            )
            if count:
                exits.append((case, k.title, count))
        (folder / "surface-fit.json").write_text(
            json.dumps(results, indent=1, allow_nan=False), encoding="utf8"
        )
    if exits:
        raise SystemExit(f"Visible intersections over 1e-7 mm^3: {exits}")


if __name__ == "__main__":
    caller = Path.cwd()
    import milli_sim

    with milli_sim.session():
        main(caller)
