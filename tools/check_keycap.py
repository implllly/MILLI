"""Keycap gauge checks. Isolated initial states and loads, never policy actions."""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.keycap import BOARD, Keycap
from milli_living.roster import yaw


def setup(seed):
    scene = Keycap(seed)
    root = ET.fromstring(
        '<mujoco><option timestep=".0005" integrator="implicitfast" cone="elliptic" '
        'impratio="12" iterations="42" tolerance="1e-10"/><worldbody/></mujoco>'
    )
    scene.assemble(root)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    scene.bind(m, d, [])
    mj.mj_step(m, d, 200)
    mj.mj_forward(m, d)
    for key in ("keyboard", "keycap"):
        assert m.joint(key + "/free").type[0] == mj.mjtJoint.mjJNT_FREE
        assert abs(d.body(key).xpos[2]) < 0.00015
    assert m.neq == 0 and m.nu == 0 and not d.warning.number.any()
    assert not scene.measure(m, d, 0.1)["success"]
    return scene, m, d


def probe(offset_mm):
    # Set up an isolated, already aligned metrology sample from above.
    # No hands in this test. A correct score must never award task success.
    scene, m, d = setup(13)
    i = int(m.joint("keycap/free").qposadr[0])
    stem = d.body("switch")
    d.qpos[i : i + 3] = stem.xpos + stem.xmat.reshape(3, 3) @ [offset_mm * 0.001, 0.0, 0.0039]
    d.qpos[i + 3 : i + 7] = stem.xquat
    d.qvel[:] = 0.0
    cap = m.body("keycap").id
    peak = 0.0
    seated = False
    for step in range(370):
        d.xfrc_applied[cap, 2] = -max(0.0, min(0.9, 0.009 * step, 0.009 * (238 - step)))
        mj.mj_step(m, d, 4)
        mj.mj_forward(m, d)
        out = scene.measure(m, d, 0.002)
        peak = max(peak, out["travel_mm"])
        seated |= out["seated"] and out["travel_mm"] > 2.0
        assert not out["success"] and not d.warning.number.any()
    print(f"offset {offset_mm} mm, travel {peak:.3f} mm, seated under load {seated}, final {out}")
    return seated, out


def main():
    for seed in range(1024):
        scene = Keycap(seed)
        p = yaw(scene.angle).T @ np.subtract(scene.source, scene.board)
        gap = np.maximum(np.abs(p[:2]) - np.array(BOARD[:2]) / 2, 0.0)
        assert np.linalg.norm(gap) > 29.0
        assert scene.layout == Keycap(seed).layout
    for seed in range(8):
        setup(seed)
    good, end = probe(0.0)
    bad, _ = probe(4.0)
    assert good and end["seated"] and end["returned"] and not bad


if __name__ == "__main__":
    main()
