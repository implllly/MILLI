"""Offline PCO air-gap, pitch and free-drop tests. Does not drive a policy.

Run from the project root via bash milli python tools/check_bottle.py.
Only this offline clearance gauge prescribes relative poses.
"""

import math
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.bottle import PITCH, Bottle, clear_home
from milli_living.parts import azimuth, relative, wrap


def bench(seed):
    root = ET.fromstring(
        '<mujoco><option timestep=".0005" integrator="implicitfast" '
        'cone="elliptic" impratio="12" iterations="42" tolerance="1e-10"/>'
        "<worldbody/></mujoco>"
    )
    scene = Bottle(seed)
    scene.assemble(root)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mj.MjData(model)
    scene.bind(model, data, [])
    assert model.nv == 12 and model.neq == 0
    assert model.jnt_type.tolist() == [mj.mjtJoint.mjJNT_FREE] * 2
    assert model.body_geomnum[0] == 1 and model.geom(0).name == "desk/top"
    return scene, model, data


def gauge(m, d, gap, phase):
    mj.mj_resetData(m, d)
    d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    d.qpos[7:10] = d.qpos[:3] + [0.0, 0.0, gap / 1000.0]
    a = math.radians(phase / 2)
    d.qpos[10:14] = [math.cos(a), 0.0, 0.0, math.sin(a)]
    mj.mj_forward(m, d)
    return 1000.0 * min(d.contact.dist, default=0.0)


def press_and_turn(speed):
    """Free drop from one aligned start, then an external load. No position servo."""
    scene, m, d = bench(4)
    gauge(m, d, gap=8.50, phase=80.0)
    # Separate observer to check the helical trace alone. No hands are
    # present. The actual scene must reject the entire externally driven test.
    tracker = Bottle(4)
    tracker.lifted = True
    previous, travel = 80.0, 0.0
    motion = []
    moving = 3300 if speed > 0 else 1500
    end = moving + (1500 if speed > 0 else 500)
    pull_gap = 0.0
    for step in range(end):
        pressing = step < moving
        pulling = speed > 0 and moving + 500 <= step < moving + 1000
        # The blank rests on the bare desk. The cap receives no lateral or
        # tilt correction. Shaft torque has a speed limit and a hard bound.
        d.xfrc_applied[scene.cap, 2] = (
            -0.05 * min(1.0, step / 75.0) if pressing else (0.065 if pulling else 0.0)
        )
        torque = np.clip(0.00025 * (-speed - d.qvel[-1]), -0.00055, 0.00055)
        d.xfrc_applied[scene.cap, 5] = torque if speed and 60 <= step < moving else 0.0
        mj.mj_step(m, d)
        if step % 4:
            continue
        mj.mj_forward(m, d)
        angle = azimuth(relative(d, "bottle", "cap")[1])
        travel += wrap(previous - angle)
        previous = angle
        result = scene.measure(m, d, 0.002)
        assert not result["success"] and not d.warning.number.any()
        gap = result["gap_mm"]
        tracker._track(
            gap, result["lateral_mm"], result["tilt_deg"], angle, result["thread_contact"]
        )
        if 1 < gap < 5 and pressing:
            motion.append((travel / 360.0, gap))
        if pulling:
            pull_gap = max(pull_gap, abs(gap))
    print(f"load probe {speed:+.1f} rad/s: turn {travel:.2f} deg, released gap {gap:.4f} mm")
    if speed > 0:
        assert tracker.engaged and tracker.rotation > 450.0
        assert abs(gap) < 0.14 and pull_gap < 0.5 and len(motion) > 50
        pitch = -np.polyfit(*np.array(motion).T, 1)[0]
        print(f"measured lead {pitch:.4f} mm/turn, max pull gap {pull_gap:.4f} mm")
        assert abs(pitch - PITCH) < 0.06
    else:
        assert gap > 3.0 and tracker.rotation < 450.0


def run():
    assert not clear_home((366.0, -128.0))
    for seed in range(4096):
        layout = Bottle(seed).layout
        assert 316.0 <= layout["bottle_mm"][0] <= 374.0
        assert clear_home(layout["bottle_mm"][:2])
        assert abs(layout["cap_mm"][1] - layout["bottle_mm"][1]) >= 81.0
    for seed in (0, 4, 53, 91):
        s, m, d = bench(seed)
        mj.mj_step(m, d, 400)
        mj.mj_forward(m, d)
        assert not d.warning.number.any() and np.all(np.isfinite(d.qpos))
        assert not s.measure(m, d, 0.2)["success"]
        assert np.linalg.norm(d.qpos[:3] - m.qpos0[:3]) < 0.001
        assert np.linalg.norm(d.qpos[7:10] - m.qpos0[7:10]) < 0.001
    # Matched right-hand sweep should pass. A 180-degree phase error or
    # straight push through the same depth should encounter both rib surfaces.
    clear = min(gauge(m, d, z, z * 360 / PITCH) for z in np.linspace(0.0, 10.0, 101))
    blocked = gauge(m, d, PITCH, 180.0)
    assert clear >= -0.015, clear
    assert blocked < -0.25 and any(s.threads[a] and s.threads[b] for a, b in d.contact.geom)
    print(
        f"bare table, two free parts, pitch {PITCH} mm, minimum clearance sample "
        f"{clear:.4f} mm, crossed flank {blocked:.4f} mm"
    )
    # A pre-positioned cap must not be credited without manipulation history.
    gauge(m, d, 0.0, 0.0)
    mj.mj_step(m, d, 500)
    mj.mj_forward(m, d)
    report = s.measure(m, d, 0.25)
    assert not report["success"] and not report["lifted"]
    assert abs(report["gap_mm"]) < 0.14 and not d.warning.number.any(), report
    for speed in (0.0, -10.0, 10.0):
        press_and_turn(speed)
    # Observer-only unit tests for right-hand progress and phase loss.
    s.lifted = True
    for angle in range(720, -1, -5):
        s._track(PITCH * angle / 360.0, 0.0, 0.0, angle % 360.0, True)
    assert s.engaged and abs(s.rotation - 720) < 0.001
    s._track(0.0, 0.0, 0.0, 180.0, True)
    assert not s.engaged
    for h in np.linspace(2 * PITCH, 0.0, 61):
        s._track(h, 0.0, 0.0, 0.0, True)
    assert not s.engaged and s.rotation == 0
    print("settling, pre-seated reset rejection, crossed-thread and push-only checks passed")


if __name__ == "__main__":
    run()
