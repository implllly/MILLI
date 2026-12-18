"""Standalone connector metrology, entirely separate from the episode builder.

A pair of instrument jaws and a force-limited Cartesian loading probe are
present ONLY in this bench test. The free cable starts in the aligned jaws.
No policy, grasp performance or electrical continuity is being measured.
"""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.laptop_usbc import DEPTH, HEIGHT, TIP, LaptopUSB
from milli_living.parts import HANDS, PART, add, box


def load(offset=0.0, tilt=0.0, instrumented=True, length=38, shallow=False, roll=0.0):
    scene = LaptopUSB(4)
    scene.angle = 0.0
    scene.port = np.array([460.0, 0.0, HEIGHT + 0.002])
    scene.start = scene.port + [-(TIP + 2.0), offset, 0.0]
    scene.heading = np.deg2rad(tilt)
    scene.route = np.zeros(length)
    scene.route[4:13] = 0.18
    root = ET.fromstring(
        '<mujoco><compiler angle="radian"/><option timestep=".0005" '
        'integrator="implicitfast" cone="elliptic" impratio="12" '
        'iterations="42" tolerance="1e-10"/><worldbody/></mujoco>'
    )
    scene.assemble(root)
    if roll:
        from milli_living.roster import quat

        a = np.deg2rad(roll)
        c, s = np.cos(a), np.sin(a)
        q = quat(np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]))
        root.find(".//body[@name='lead']").set("quat", q)
    assert not root.findall("equality/*") and not root.findall(".//body[@mocap='true']")
    if instrumented:
        for j in range(2):
            jaw = add(root.find("worldbody"), "body", name=f"jaw{j}", mocap="true")
            box(
                jaw,
                f"finger{j}",
                (0, 0, 0),
                (11.0, 1.0, 6.0),
                category=HANDS,
                mask=PART,
                mu=0.84,
                ref=0.0015,
            )
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    pads = [m.body(f"jaw{k}").id for k in range(2)] if instrumented else []
    scene.bind(m, d, [SimpleNamespace(pads=pads)])
    p = m.joint("lead/free").qposadr[0]
    v = m.joint("lead/free").dofadr[0]
    travel, rate, k, c = (
        (0.00708, 0.000037, 3800.0, 4.0) if shallow else (0.00793, 0.000037, 3800.0, 4.0)
    )
    for i in range(1400):
        x = scene.start * 0.001 + [min(travel, rate * i), 0.0, 0.0]
        gap = 0.006498 + np.clip((i - 298) * 0.00013, 0.0, 0.005)
        for j in range(len(pads)):
            d.mocap_pos[j] = x + [-0.01, (1 - 2 * j) * gap, 0]
        if i < 300:
            d.qfrc_applied[v : v + 3] = np.clip(
                (x - d.qpos[p : p + 3]) * k - c * d.qvel[v : v + 3], -3.9, 3.9
            )
            d.qfrc_applied[v + 2] += 0.049
            delta = np.zeros(3)
            mj.mju_subQuat(delta, d.qpos[p + 3 : p + 7], m.qpos0[p + 3 : p + 7])
            d.qfrc_applied[v + 4 : v + 6] = -0.70 * delta[1:] - 0.00066 * d.qvel[v + 4 : v + 6]
            d.qfrc_applied[v + 4] += 0.00075 * np.cos(np.deg2rad(roll))
        else:
            d.qfrc_applied[:] = 0.0
        mj.mj_step(m, d)
        result = scene.measure(m, d, m.opt.timestep)
        if i < 799:
            assert not result["success"]
    assert not d.warning.number.any() and not np.any(d.qfrc_applied)
    print(
        f"offset={offset} tilt={tilt} roll={roll} jaws={instrumented} links={length} shallow={shallow}",
        result,
        flush=True,
    )
    return result


if __name__ == "__main__":
    for length in (21, 24, 29, 32, 35, 36, 37, 38, 39):
        aligned = load(length=length)
        assert aligned["success"] and aligned["spring_contact"] and aligned["released"]
    assert load(length=28, roll=180.0)["success"]
    # A shorter stroke can touch the contact and remain shallow.
    partial = load(length=32, shallow=True)
    assert (
        partial["spring_contact"] and not partial["success"] and partial["depth_mm"] < DEPTH - 0.34
    )
    for placement in [dict(offset=2.6), dict(tilt=16.0), dict(roll=90.0)]:
        bad = load(**placement)
        assert not bad["success"] and not bad["seated"] and not bad["loaded"]
    # Correct insertion by external force alone cannot pass without a grasp.
    no_hand = load(instrumented=False)
    assert no_hand["seated"] and not no_hand["success"] and not no_hand["lifted"]
