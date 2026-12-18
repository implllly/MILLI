"""Bench-test the slide over an oval outlet with restrained and loose configurations.

The inlet is held only in the isolated loading test. A PD test load brings
the tip into contact then lets go. No robot is credited in these trials.
"""

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.ear_tip import AXES, CENTER, ORIGIN, EarTip, yaw


def setup(seed=1, mode="free", offset=0.0, twist=0.0):
    s = EarTip(seed)
    if mode != "free":
        s.heading = 0.0
        s.bud = np.array([360.0, 0.0, 0.005])
        s.R = AXES @ yaw(math.radians(twist))
        s.start = s.bud + ORIGIN - CENTER + AXES @ [offset, 0.0, 1.0]
    root = ET.fromstring(
        '<mujoco><compiler angle="radian"/><option timestep=".0005" integrator="implicitfast" cone="elliptic" impratio="12" iterations="42" tolerance="1e-10"/><worldbody/></mujoco>'
    )
    s.assemble(root)
    if mode != "free":
        bud = root.find('.//body[@name="earpiece"]')
        bud.remove(bud.find("freejoint"))
        bud.attrib["mocap"] = "true"
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    s.bind(m, d, [])
    mj.mj_forward(m, d)
    return s, m, d


def run(offset=0.0, twist=0.0):
    s, m, d = setup(1, "test", offset, twist)
    p = m.joint("sleeve/free").qposadr[0]
    v = m.joint("sleeve/free").dofadr[0]
    mx = np.zeros(2)
    for i in range(860):
        if i < 335:
            x = (s.start - min(i / 255.0, 1.0) * 4.91 * AXES[:, 2]) * 0.001
            d.qfrc_applied[v : v + 3] = np.clip(
                (x - d.qpos[p : p + 3]) * 440.0 - 0.45 * d.qvel[v : v + 3], -0.42, 0.42
            )
            d.qfrc_applied[v + 2] += 0.004
            d.qfrc_applied[v + 3 : v + 6] = (
                -0.0000078 * d.qvel[v + 3 : v + 6]
                - 0.009
                * Rotation.from_matrix(
                    s.R.T @ Rotation.from_quat(np.roll(d.qpos[p + 3 : p + 7], -1)).as_matrix()
                ).as_rotvec()
            )
        else:
            d.qfrc_applied[:] = 0.0
        mj.mj_step(m, d)
        r = s.measure(m, d, 0.0005)
        mx = np.maximum(mx, r["spread_mm"])
        assert not r["success"]
    assert not d.warning.number.any()
    print(
        offset,
        twist,
        "max spread (mm)",
        np.round(mx, 3),
        "depth (mm)",
        round(r["depth_mm"], 3),
        "seated",
        r["seated"],
        flush=True,
    )
    return r, mx


if __name__ == "__main__":
    for i in range(6):
        s, m, d = setup(i)
        assert m.nmocap == 0 and not m.neq and (m.jnt_type == mj.mjtJoint.mjJNT_FREE).sum() == 2
        mj.mj_step(m, d, 520)
        assert not s.measure(m, d, 0.26)["success"] and not d.warning.number.any()
    aligned, spread = run()
    assert aligned["seated"] and min(spread) > 0.23 and max(aligned["spread_mm"]) < 0.11
    for offset, twist in [(0.87, 0.0), (0.0, 90.0), (0.0, 18.0)]:
        result, _ = run(offset, twist)
        assert not result["seated"]
