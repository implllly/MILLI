"""Offline CAD and mechanism tests for the hinged box. No policy is used."""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "engine"))
from milli_living.lockbox import AXIS, FACE, Lockbox


def bench(mode):
    s = Lockbox(0)
    s.angle = 0.0
    s.center = np.array([400.0, 0.0, 0.005])
    s.key_yaw = 0.0
    s.start = s.center + [0.0, FACE + 1.0, AXIS]
    root = ET.fromstring(
        '<mujoco><compiler angle="radian"/><option timestep=".0005" '
        'integrator="implicitfast" cone="elliptic" impratio="12" '
        'iterations="42" tolerance="1e-10"/><worldbody/></mujoco>'
    )
    s.assemble(root)
    assert len(root.findall(".//freejoint")) == 2 and not root.findall(".//body[@mocap='true']")
    if mode != "free":
        # Test instrument holds the CAD key. No change to the latch, lid or box.
        key = root.find('.//body[@name="bow"]')
        key.remove(key.find("freejoint"))
        key.attrib["mocap"] = "true"
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    s.bind(m, d, [])
    hinge = m.joint("box/hinge").dofadr[0]
    mj.mj_forward(m, d)
    travel = overlap = 0.0
    contact = False
    for i in range(1030):
        if mode != "free":
            q = d.body("box").xpos
            R = d.body("box").xmat.reshape(3, 3)
            turn = np.clip((i - 320) / 310.0, 0.0, 1.0) * 1.54 if mode == "turn" else 0.0
            depth = -1.0 + np.clip(i / 285.0, 0.0, 1.0) * 11.125 if mode != "locked" else -1.0
            d.mocap_pos[0] = q + R @ np.array([0.0, FACE - depth, AXIS]) * 0.001
            r = Rotation.from_matrix(R @ Rotation.from_euler("y", turn - np.pi / 2).as_matrix())
            d.mocap_quat[0] = np.roll(r.as_quat(), 1)
            if i > 665:
                d.qfrc_applied[hinge] = 0.072
        mj.mj_step(m, d)
        result = s.measure(m, d, m.opt.timestep)
        if result["tooth_contact"]:
            overlap = max(overlap, -1000.0 * d.contact.dist.min())
            contact = True
        travel = max(result["latch_deg"], travel)
        # Even a mechanically open lid cannot earn credit without a pickup.
        assert not result["success"] and not result["unlocked"]
    assert not d.warning.number.any()
    print(
        mode,
        "lid / latch (deg)",
        round(result["lid_deg"], 3),
        round(travel, 3),
        "max overlap (mm)",
        round(overlap, 3),
    )
    if mode == "turn":
        assert contact and travel > 6.0 and result["lid_deg"] > 20.0 and overlap < 0.25
        assert result["bypass"]
    else:
        assert not contact and travel < 1.0 and abs(result["lid_deg"]) < 0.5


if __name__ == "__main__":
    with np.load(
        ROOT / "engine/milli_living/lock_assets/details.npz", allow_pickle=False
    ) as drawings:
        np.testing.assert_allclose(
            np.ptp(drawings["Key-round_v"], axis=0), [32.0, 54.468, 5.0485], atol=0.001
        )
        assert len(drawings["Chest_f"]) == 87756 and len(drawings["Lid_f"]) == 133314
    for trial in ("free", "locked", "insert", "turn"):
        bench(trial)
