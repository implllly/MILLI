"""Build or validate the seed-17 Everyday product examples.

Run through bash milli python tools/everyday_mjcf.py. Only --build writes,
and its destination must be new. A stocked variant shares the empty model's
mesh directory. Never silently replace a different mesh with the same name.
"""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples" / "everyday-mjcf"


def package(source, target, stocked):
    target.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(source / "table.xml")
    for node in tree.iter():
        if "file" not in node.attrib:
            continue
        name = node.attrib["file"]
        incoming = (source / name).read_bytes()
        out = target / name
        out.parent.mkdir(exist_ok=True)
        if out.exists():
            if out.read_bytes() != incoming:
                raise ValueError(f"conflicting assets for {out}")
        else:
            out.write_bytes(incoming)
    ET.indent(tree)
    xml = target / ("stocked.xml" if stocked else "table.xml")
    xml.write_text(ET.tostring(tree.getroot(), encoding="unicode") + "\n", encoding="utf-8")


def build(directory, designs):
    import milli_sim

    directory.mkdir(parents=True, exist_ok=False)
    with milli_sim.session(), TemporaryDirectory() as temp:
        from milli_living.product_table import export_scene

        for model, stocked in designs:
            out = Path(temp) / (model + ("-stocked" if stocked else ""))
            result = export_scene(model, out, seed=17, contents=stocked)
            if not result["valid_path"] or result["warnings"]:
                raise RuntimeError(result)
            package(out, directory / model, stocked)


def check(directory, designs):
    paths = [directory / name / ("stocked.xml" if stocked else "table.xml")
             for name, stocked in designs]
    if set(directory.glob("*/*.xml")) != set(paths):
        raise ValueError(f"missing or unexpected model files under {directory}")
    rows = {}
    used = set()
    for path in paths:
        for node in ET.parse(path).iter():
            if "file" not in node.attrib:
                continue
            asset = (path.parent / node.attrib["file"]).resolve(strict=True)
            asset.relative_to(path.parent / "shapes")
            used.add(asset)
        m = mj.MjModel.from_xml_path(str(path))
        d = mj.MjData(m)
        mj.mj_step(m, d, nstep=100)
        if m.nu or not m.nmesh or not np.isfinite(d.qpos).all() or any(d.warning.number):
            raise RuntimeError(f"invalid arm-independent scene {path}")
        rows[str(path.relative_to(directory))] = dict(joints=m.njnt, meshes=m.nmesh)
    if used != set(directory.glob("*/shapes/*")):
        raise ValueError("unreferenced or missing assets")
    print(json.dumps(rows, indent=2))


def main():
    import milli_sim

    with milli_sim.session():
        from milli_living.product_index import NAMES_ZH

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, help="export and check in a new directory")
    args = parser.parse_args()
    designs = [(name, False) for name in NAMES_ZH] + [("cabinet", True), ("chest", True)]
    if args.build:
        build(args.build.resolve(), designs)
    check((args.build or EXAMPLES).resolve(), designs)


if __name__ == "__main__":
    main()
