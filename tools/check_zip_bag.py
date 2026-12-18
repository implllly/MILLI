"""External metrology for the single-track bag. Never used by a rollout."""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.parts import DETAIL, HANDS, add, box
from milli_living.zip_bag import COUNT, MOUTH, PITCH, X, ZipBag


def check(seed):
    s = ZipBag(seed)
    s.angle = 0.0
    s.center = np.array([400.0, 0.0, 0.012])
    root = ET.fromstring(
        '<mujoco><compiler angle="radian"/><option timestep=".0005" '
        'integrator="implicitfast" cone="elliptic" impratio="12" '
        'iterations="42" tolerance="1e-10"/><worldbody/></mujoco>'
    )
    s.assemble(root)
    assert len(root.findall(".//freejoint")) == 1 and not root.findall(".//body[@mocap='true']")
    jaw = add(root.find("worldbody"), "body", name="gauge", mocap="true")
    box(
        jaw,
        "finger",
        (0.0, 0.0, 0.0),
        (8.0, 7.0, 4.0),
        category=HANDS,
        mask=DETAIL,
        mu=0.34,
        ref=0.0015,
        condim=3,
    )
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    s.bind(m, d, [SimpleNamespace(pads=[m.body("gauge").id])])

    def step(x, bottom, count=1):
        d.mocap_pos[0] = (s.center + [x, MOUTH, bottom + 2.0]) * 0.001
        for _ in range(count):
            mj.mj_step(m, d)
            s.on_contact(m, d)
            if round(d.time / m.opt.timestep) % 4 == 0:
                mj.mj_forward(m, d)
                step.report = s.measure(m, d, 0.002)
            assert np.max(abs(d.qpos[s.pos[:, 0]])) < 0.003
        return step.report

    step.report = None

    def press(i):
        for z in np.linspace(4.4, 1.773, 60):
            assert not step(X[i], z)["success"]
        assert not step(X[i], 1.773, 20)["released"]
        for z in np.linspace(1.773, 4.4, 24):
            assert not step(X[i], z)["success"]

    assert step(0, 4.65, 180)["closed"] == 0
    mid = COUNT // 2
    for i in range(COUNT):
        if i != mid:
            press(i)
    skipped = step(0, 6.5, 480)
    assert not skipped["success"] and skipped["closed"] == COUNT - 1
    assert abs(skipped["open_length_mm"] - PITCH) < 1.0e-8
    press(mid)
    closed = step(0, 6.5, 480)
    assert closed["success"] and closed["closed"] == COUNT and closed["released"]
    # In the test copy only, spread both webs of a previously closed segment.
    for side in (-1, 1):
        d.qfrc_applied[m.joint(f"seam/{mid}/spread{side}").dofadr[0]] = 0.088
    step(0, 6.5, 55)
    d.qfrc_applied[:] = 0.0
    reopened = step(0, 6.5, 198)
    assert reopened["closed"] == COUNT - 1 and not reopened["success"]
    assert not d.warning.number.any()
    print(
        seed,
        "miss / closed / reopened",
        skipped["closed"],
        closed["closed"],
        reopened["closed"],
        flush=True,
    )


if __name__ == "__main__":
    for seed in (4, 0, 5, 13, 42, 153, 72, 815):
        check(seed)
