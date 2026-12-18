"""Record a released product scene for a material render, measured in mm."""

import argparse
import json
from pathlib import Path


def capture(folder, name, seed, *, contents=False):
    from milli_living.product_table import tabletop

    kit, r, _, _, _ = tabletop(name, seed, contents=contents)
    folder = folder / name
    folder.mkdir(exist_ok=True, parents=True)
    items = kit.draw(folder / f"parts-{seed}.npz")
    r["items"] = items
    r["dimensions"] = kit.dims
    (folder / f"release-{seed}.json").write_text(
        json.dumps(r, ensure_ascii=False, allow_nan=False, indent=1), encoding="utf8"
    )
    print(
        name,
        seed,
        max(r["velocity_mm_s"].values()),
        max(r["rotation_rad_s"].values()),
        len(r["initial_overlap"]),
        flush=True,
    )
    if r["initial_overlap"]:
        print(r["initial_overlap"][:2])


def main(caller):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("names", nargs="+")
    parser.add_argument("--seeds", nargs="+", type=int, default=[17, 93])
    parser.add_argument(
        "--contents", action="store_true", help="Include loose household contents in the furniture"
    )
    a = parser.parse_args()
    if a.folder is not None:
        a.folder = (caller / a.folder).resolve()
    for name in a.names:
        for seed in a.seeds:
            capture(a.folder.resolve(), name, seed, contents=a.contents)


if __name__ == "__main__":
    caller = Path.cwd()
    try:
        import milli_sim
    except ImportError:
        main(caller)
    else:
        with milli_sim.session():
            main(caller)
