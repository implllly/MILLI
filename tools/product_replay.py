"""Derive world-space poses from recorded generalized coordinates, without fitting a motion path."""

import argparse
import json
from pathlib import Path

import milli_sim


def dump(root, out, case):
    import mujoco as mj

    path = root / case
    doc = json.loads((path / "turn.json").read_text(encoding="utf8"))
    if not all(a["valid"] for a in doc["trials"]):
        raise ValueError("Do not present a failed mechanical trial as verified.")
    m = mj.MjModel.from_xml_path(str(path / "table.xml"))
    d = mj.MjData(m)
    tr = doc["trials"][1]["trace"]
    for v in tr:
        d.qpos[:] = v.pop("qpos")
        mj.mj_kinematics(m, d)
        v["poses"] = {
            m.body(i).name: [(d.xpos[i] * 1000.0).tolist(), d.xmat[i].reshape(3, 3).tolist()]
            for i in range(1, m.nbody)
        }
    dest = out / case / "play.json"
    dest.parent.mkdir(exist_ok=True, parents=True)
    dest.write_text(json.dumps(tr, allow_nan=False, separators=(",", ":")), encoding="utf8")
    print(case, len(tr), tr[-1]["t"], flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("simulation", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    a.simulation, a.out = a.simulation.resolve(), a.out.resolve()
    with milli_sim.session():
        for n in ["cabinet", "chest"]:
            dump(a.simulation, a.out, n)
