"""Matched-key contact checks in an isolated numerical instrument.

The component tests compare identical opening loads. The separate jaw
test applies forces solely to the test hand. Neither helper is part of
an episode or a robot policy. All production joints and collisions remain.
"""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from math import pi, radians

from milli_living.cabinet import AXIS, DEPTH, DoorKey
from milli_living.parts import body, box, inertia, relative
from milli_living.roster import HANDS, PART, yaw


def setup(aligned=False, delta=0.0, seed=4, pads=False, gap=2.24):
    s = DoorKey(seed)
    s.origin = np.array([480.0, 0.0, 0.025])
    s.angle = pi * 0.5
    if aligned:
        s.heading = s.angle
        s.start = s.origin + yaw(s.angle) @ [0.0, -DEPTH + 0.08 + delta, AXIS]
    root = ET.fromstring(
        '<mujoco><compiler angle="radian"/><option timestep=".0005" '
        'integrator="implicitfast" cone="elliptic" impratio="12" '
        'iterations="42" tolerance="1e-10"/><worldbody/></mujoco>'
    )
    s.assemble(root)
    if pads:
        carrier = body(
            root.find("worldbody"),
            "clamp",
            s.start + yaw(s.angle) @ [0.0, 53.0, 0.0],
            s.angle,
            free=True,
        )
        inertia(carrier, 0.041, (0, 0, 0), (14.0, 14.0, 14.0))
        for k in range(2):
            pad = body(carrier, "pad" + str(k), (0, 0, (1.5 + gap / 2) * (1 - 2 * k)))
            box(
                pad,
                "pad/" + str(k),
                (0, 0, 0),
                (11.6, 4.83, 3.0),
                category=HANDS,
                mask=PART,
                mu=1.24,
                ref=0.0013,
            )
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    s.bind(m, d, [SimpleNamespace(pads=[m.body("pad0").id, m.body("pad1").id])] if pads else [])
    mj.mj_forward(m, d)
    return s, m, d


def loaded(angle=91.0, extra=0.0, torque=0.21, align=True):
    s, m, d = setup(align, extra)
    j = m.joint("key/free").dofadr[0]
    v = m.joint("door/swing").dofadr[0]
    for k in range(2520):
        tt = k * 0.0005
        if align and tt < 0.702:
            p, U = relative(d, "escutcheon", "key")
            rot = Rotation.from_matrix(
                U.T @ Rotation.from_euler("y", -min(1.0, tt / 0.47) * radians(angle)).as_matrix()
            ).as_rotvec()
            err = yaw(s.angle) @ ([0.0, -DEPTH + 0.16 + extra, 0.0] - p) * 0.001
            f = np.clip(2200.0 * err - 7.0 * d.qvel[j : j + 3], -1.5, 1.5)
            f[2] += 0.1246
            d.qfrc_applied[j : j + 3] = f
            d.qfrc_applied[j + 3 : j + 6] = np.clip(
                rot * 0.134 - d.qvel[j + 3 : j + 6] * 0.00076, -0.009, 0.009
            ) + np.cross([0.0, 0.033, 0.0], U.T @ yaw(s.angle).T @ [0.0, 0.0, 0.1246])
        else:
            d.qfrc_applied[:] = 0.0
        d.qfrc_applied[v] = torque if tt > 0.77 else 0.0
        mj.mj_step(m, d)
        if k % 4 == 3:
            mj.mj_forward(m, d)
            out = s.measure(m, d, 0.002)
            assert not out["success"] and not d.warning.number.any()
    print("key present", align, "turn", angle, "swing", out["swing_deg"], "bolts", out["bolts_mm"])
    return out


def run(gap=2.24, travel=25.63):
    s, m, d = setup(True, DEPTH + 5.92, pads=True, gap=gap)
    j = m.joint("clamp/free").dofadr[0]
    pose = yaw(s.angle)

    def ease(u):
        t = max(0.0, min(1.0, u))
        return t * t * (3.0 - 2.0 * t)

    for i in range(4500):
        t = i * 0.0005
        depth = 6.0 - (travel + 5.0) * ease((t - 0.08) / 0.462)
        spin = radians(91.0) * ease((t - 0.607) / 0.63)
        swing = radians(16.0) * ease((t - 1.342) / 0.635)
        arm = d.body("clamp")
        Q = arm.xmat.reshape(3, 3)
        hinge = np.array([-0.17745, 0.0018, 0.0])
        x = s.origin * 0.001 + pose @ (
            hinge + yaw(swing) @ ([0.0, (53.0 + depth) * 0.001, AXIS * 0.001] - hinge)
        )
        target = pose @ yaw(swing) @ Rotation.from_euler("y", -spin).as_matrix()
        dr = Rotation.from_matrix(Q.T @ target).as_rotvec()
        forces = d.qfrc_applied[j : j + 6]
        forces[:3] = np.clip(5400.0 * (x - arm.xpos) - 22.0 * d.qvel[j : j + 3], -3.0, 3.0)
        forces[2] += (0.041 + 0.0127) * 9.81
        forces[3:] = np.clip(0.89 * dr - 0.0045 * d.qvel[j + 3 : j + 6], -0.04, 0.04)
        mj.mj_step(m, d)
        if i % 4 == 3:
            mj.mj_forward(m, d)
            r = s.measure(m, d, 0.002)
            assert not d.warning.number.any() and np.isfinite(d.qpos).all()
            assert not d.qfrc_applied[:j].any() and not d.qfrc_applied[j + 6 :].any()
            if r["success"]:
                assert r["seated"] and r["unlocked"] and not r["forced"]
    print("jaw stroke", travel, "gap", gap, "opened", r["success"], "angle", r["swing_deg"])
    return r


if __name__ == "__main__":
    for seed in range(2048):
        s = DoorKey(seed)
        assert s.layout == DoorKey(seed).layout
        assert s.start[2] < 1.22
    locked = loaded(0.0, align=False)
    straight = loaded(0.0)
    turned = loaded()
    assert max(locked["swing_deg"], straight["swing_deg"]) < 0.25
    assert turned["swing_deg"] > 12.0 and min(turned["bolts_mm"]) > 9.0
    assert not turned["success"] and not turned["lifted"]
    held = run()
    assert held["success"] and held["bolts_clear"] and held["swing_deg"] > 14.0
    assert not run(travel=23.0)["success"]
    assert not run(travel=13.6)["success"]
    assert not run(gap=2.55)["success"]
