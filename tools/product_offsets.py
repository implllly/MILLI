"""Transverse offset at the seated pose, comparing contact and appearance.

Run under the project Python with engine on PYTHONPATH and manifold3d installed.
Pass --report to save JSON. This is an offline geometry probe, never a task score.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np


def surface_probe(step):
    import manifold3d as mf

    shapes = {}
    fixed = []
    moving = []
    seq = step.kit.surfaces
    for i, s in enumerate(seq):
        if s.body in step.fixed:
            group, p = fixed, step.fixed[s.body]
        elif s.body in step.free:
            group, p = moving, [step.end, 0, 0]
        else:
            continue
        q = s.vertices + p
        group.append((i, q.min(0), q.max(0), tuple(p)))

    def mesh(i):
        if i not in shapes:
            s = seq[i]
            obj = mf.Manifold(
                mf.Mesh64(
                    vert_properties=np.ascontiguousarray(s.vertices, dtype=np.float64),
                    tri_verts=np.ascontiguousarray(s.faces, dtype=np.uint64),
                )
            )
            assert obj.status() == mf.Error.NoError
            shapes[i] = obj
        return shapes[i]

    def test(y, z):
        delta = np.array([0, y, z])
        for i, lo, hi, p in fixed:
            for j, a, b, q in moving:
                if np.min(np.minimum(hi, b + delta) - np.maximum(lo, a + delta)) < 1.0e-7:
                    continue
                intersection = mesh(i).translate(p) ^ mesh(j).translate(q + delta)
                volume = intersection.volume()
                assert intersection.status() == mf.Error.NoError and np.isfinite(volume)
                if abs(volume) > 1.0e-7:
                    return [seq[i].label, seq[j].label]
        return None

    return test


def interval(test, sign):
    calls = 0

    def run(dist):
        nonlocal calls
        calls += 1
        return test(sign[0] * dist, sign[1] * dist)

    if run(0.0):
        raise ValueError("The centered final pose is already in interference")
    lo = 0.0
    for i in range(1, 33):
        hi = 0.025 * i
        pair = run(hi)
        if pair:
            for _ in range(5):
                mid = (lo + hi) / 2
                if p := run(mid):
                    hi = mid
                    pair = p
                else:
                    lo = mid
            return dict(clear_mm=round(lo, 9), hit_mm=round(hi, 9), pair=pair, queries=calls)
        lo = hi
    return dict(clear_mm=round(lo, 9), hit_mm=None, pair=None, queries=calls)


def evaluate(names):
    from milli_living.product_lab import NAMES, Gauge, kit_for, sweeps

    result = []
    for case in names or NAMES:
        kit = kit_for(case)
        for step in sweeps(kit):
            probe = Gauge(kit, step.fixed, step.free)
            test = surface_probe(step)

            def contact(y, z, *, probe=probe, step=step):
                depth, pair = probe.at([step.end, y, z])
                return pair if depth > 0.0001 else None

            entry = dict(model=case, stage=step.title, x_mm=step.end, directions={})
            for axis, vec in (("+Y", (1, 0)), ("-Y", (-1, 0)), ("+Z", (0, 1)), ("-Z", (0, -1))):
                a = interval(contact, vec)
                b = interval(test, vec)
                entry["directions"][axis] = dict(contact=a, surface=b)
                print(case, step.title, axis, a["hit_mm"], b["hit_mm"], flush=True, file=sys.stderr)
            result.append(entry)
    return dict(
        mujoco_threshold_mm=0.0001,
        surface_threshold_mm3=1.0e-7,
        increment_mm=0.025,
        bisections=5,
        checks=result,
    )


if __name__ == "__main__":
    import milli_sim

    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("cases", nargs="*")
    args.add_argument("--report", type=Path)
    cfg = args.parse_args()
    output = cfg.report.resolve() if cfg.report is not None else None
    if not __debug__:
        raise RuntimeError("Use with assertions enabled")
    with milli_sim.session():
        result = evaluate(cfg.cases)
    report = json.dumps(result, indent=2, allow_nan=False)
    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(report + "\n", encoding="utf-8")
    else:
        print(report)
