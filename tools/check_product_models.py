"""Regression checks for MILLI's arm-independent product inspections.

Prints a machine-readable summary, tests multiple independent gravity resets,
and fails on initial intersections, missing negative controls, detached
colliders, or an unsupported change to a catalogue datum. Motion here is
prescribed and deliberately excluded from scoring.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

import milli_sim

EXPECTED = {
    "mac-mag": (
        {"chassis": [310.84, 216.30], "port_from_midline": 81.23, "pin_count": 5},
        ["computer", "plug"],
    ),
    "mac-usb": (
        {"chassis": [310.84, 216.30], "port_from_midline": 62.73, "plug": [8.25, 2.4]},
        ["computer", "plug"],
    ),
    "p52": ({"chassis": [377.4, 252.3], "plug": [11.0, 4.5]}, ["computer", "plug"]),
    "x230": (
        {"chassis": [305.0, 206.5], "plug": [7.9, 7.9], "inner": [5.5, 5.5]},
        ["computer", "plug"],
    ),
    "jotter": (
        {"nominal_ISO_G2": 98.1, "tip_diameter": 2.54, "tank_diameter": 5.8},
        ["barrel", "spent", "button_half", "cartridge"],
    ),
    "cabinet": ({"key_length": 38.0, "key_width": 20.0}, ["cabinet", "key"]),
    "chest": ({"key_length": 46.5, "key_width": 25.0}, ["lock", "key"]),
    "pods": ({"with_tip_nominal": [21.8, 24.0, 30.9]}, ["bud", "tip"]),
}


def test(case, seeds):
    from milli_living.product_lab import kit_for, registration, sweeps
    from milli_living.product_table import tabletop

    dims, roots = EXPECTED[case]
    kit = kit_for(case)
    errors = []
    for tag, v in dims.items():
        np.testing.assert_allclose(kit.dims[tag], v, atol=1.0e-8, rtol=0.0)
    if case == "pods":
        np.testing.assert_allclose(
            kit.dims["fitted_envelope"], kit.dims["with_tip_nominal"], rtol=0.0, atol=0.01
        )
    for part in kit.surfaces:
        vf, ff = part.vertices, part.faces
        if not len(ff) or not np.isfinite(vf).all() or ff.min() < 0 or ff.max() >= len(vf):
            errors.append(f"bad triangle buffer: {part.label}")
    for s in registration(kit)["detached"]:
        errors.append("detached: " + str(s))
    probes = []
    for sweep in sweeps(kit):
        r = sweep.run()
        probes.append(
            dict(
                stage=r["stage"],
                samples=len(r["samples"]),
                peak_mm=r["peak"]["overlap_mm"],
                end_mm=r["end"]["overlap_mm"],
                negative_mm=[x["overlap_mm"] for x in r["negative"]],
                max_spread_mm=r["max_spread_mm"],
            )
        )
        if not r["valid"] or not r["negative"]:
            errors.append("invalid sweep: " + sweep.title)
        if case == "pods" and (r["max_rigid_overlap_mm"] < 0.01 or r["max_spread_mm"] <= 0):
            errors.append("missing elastic engagement")
    poses = set()
    drops = []
    for seed in seeds:
        _, r, _, _, q = tabletop(case, seed)
        if r["initial_overlap"]:
            errors.append(f"overlap {seed}: {r['initial_overlap'][:2]}")
        if r["warning"] or not np.isfinite(q).all():
            errors.append(f"unstable seed {seed}")
        state = r["start"]
        if (
            set(state["root_free"]) != set(roots)
            or state["fixed_surfaces"] != ["desk"]
            or state["gravity"][2] >= 0
        ):
            errors.append(f"root constraints {seed}")
        if (
            case in ("mac-mag", "mac-usb", "p52", "x230")
            and sum(n.startswith("cord") for n in state["poses"]) != 19
        ):
            errors.append("missing cord segments")
        a, b = state["poses"][roots[0]], state["poses"][roots[-1]]
        rel = (np.asarray(a[1]).T @ (np.array(b[0]) - a[0])).round(4)
        poses.add(tuple(rel))
        drops.append(
            dict(
                seed=seed,
                seconds=round(r["seconds"], 6),
                relative_mm=rel.tolist(),
                initial_overlaps=len(r["initial_overlap"]),
                peak_mm=r["peak_overlap_mm"],
                warnings=r["warning"],
                end_speed_mm_s=max(r["velocity_mm_s"].values()),
                end_spin_rad_s=max(r["rotation_rad_s"].values()),
            )
        )
    if len(poses) != len(set(seeds)):
        errors.append("repeated relative spawn")
    return dict(model=case, checks=probes, releases=drops, errors=errors)


def main(caller):
    import mujoco

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--models", nargs="+", choices=list(EXPECTED), default=list(EXPECTED))
    p.add_argument("--seeds", nargs="+", type=int, default=[17, 37, 93])
    p.add_argument("--report", type=Path)
    a = p.parse_args()
    if a.report is not None:
        a.report = (caller / a.report).resolve()
    results = []
    for case in a.models:
        row = test(case, a.seeds)
        print(case, len(row["releases"]), row["errors"][:3], flush=True)
        results.append(row)
    summary = dict(
        profile="product-study-1",
        mujoco=mujoco.__version__,
        models=results,
        valid=all(not r["errors"] for r in results),
    )
    content = json.dumps(summary, ensure_ascii=False, indent=1, allow_nan=False)
    if a.report:
        a.report.parent.mkdir(parents=True, exist_ok=True)
        a.report.write_text(content + "\n", encoding="utf8")
    else:
        print(content)
    if not summary["valid"]:
        raise SystemExit("Failed checks in product report")


if __name__ == "__main__":
    caller = Path.cwd()
    with milli_sim.session():
        main(caller)
