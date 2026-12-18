"""Offline MuJoCo clearance gauge, never used by a robot or a scene reset."""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from milli_living.refill import FRONT, HALF, Refill


def check(seed):
    scene = Refill(seed)
    xml = ET.fromstring(
        '<mujoco><option timestep=".0005" integrator="implicitfast" cone="elliptic" '
        'impratio="12" iterations="42" tolerance="1e-10"/><worldbody/></mujoco>'
    )
    scene.assemble(xml)
    m = mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
    d = mj.MjData(m)
    scene.bind(m, d, [])
    mj.mj_step(m, d, 600)
    mj.mj_forward(m, d)
    out = scene.measure(m, d, 0.30)
    assert not d.warning.number.any() and not out["success"]
    assert not out["entered"] and out["insertion_mm"] == 0.0
    assert out["radial_mm"] < 550.0
    assert 0.002 < d.body("barrel").xpos[2] < 0.006
    assert 0.001 < d.body("cartridge").xpos[2] < 0.003

    # Prescribed poses are only a clearance cross-check. They must never
    # award a completed action, even if a pose fits exactly.
    for offset in (0.0, 0.75):
        for depth in (5.0, 60.0, 120.0, 130.94):
            d.qpos[:] = [
                0.0,
                0.0,
                0.15,
                1.0,
                0.0,
                0.0,
                0.0,
                (FRONT - depth + HALF) * 0.001,
                offset * 0.001,
                0.15,
                1.0,
                0.0,
                0.0,
                0.0,
            ]
            mj.mj_forward(m, d)
            metrics = scene.measure(m, d, 0.25)
            assert not metrics["success"] and not metrics["fed"]
            assert abs(metrics["insertion_mm"] - depth) < 0.001
            if offset == 0.0:
                assert not d.ncon
                assert metrics["seated"] == (depth == 130.94)
            elif depth >= 60.0:
                assert d.ncon and not metrics["seated"]


if __name__ == "__main__":
    for seed in range(8):
        check(seed)
    print("refill: 8 free drops, clear centreline, rejected eccentric and pre-seated poses")
