"""Feed an actual free refill through both bores on an isolated contact bench.

The motion of three instrument surfaces is prescribed. The two parts have
full gravity and friction, with no pose edits, forces or guides after start.
The bench is independent of the episode and does not test an arm policy.
"""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.parts import HANDS, PART, add, box, relative
from milli_living.refill import FRONT, HALF, NIB, R, Refill


def simulate(offset=0.0, reverse=False, pinch=True, verbose=False):
    scene = Refill(3)
    base = 390.0
    start = base + FRONT + HALF + 4.0 + (NIB if reverse else 0.0)
    scene.layout.update(
        xy_mm=[[base, 0.0], [start, offset]], yaw_rad=[0.0, np.pi if reverse else 0.0]
    )
    root = ET.fromstring(
        '<mujoco><compiler angle="radian"/><option timestep=".0005" '
        'integrator="implicitfast" cone="elliptic" impratio="12" '
        'iterations="42" tolerance="1e-10"/><worldbody/></mujoco>'
    )
    scene.assemble(root)
    for i in range(4):
        finger = add(root.find("worldbody"), "body", name=f"probe{i}", mocap="true")
        size = (19.0, 1.0, 4.0) if i < 2 else (1.0, 5.0, 5.0)
        box(finger, f"jaw{i}", (0, 0, 0), size, category=HANDS, mask=PART, mu=0.71, ref=0.0014)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    scene.bind(
        m,
        d,
        [
            SimpleNamespace(pads=[m.body(f"probe{i}").id for i in range(2)]),
            SimpleNamespace(pads=[m.body("probe2").id, m.body("probe3").id]),
        ],
    )
    d.qpos[m.joint("cartridge/free").qposadr[0] + 2] = R * 0.001
    d.mocap_pos[3] = [0.45, 0.0, 0.13]  # Other pad on the retracted side of the pusher.
    seen = set()
    for i in range(3900):
        # Initial jaw contact before crossing the end plane, withdrawal well
        # before the shoulder reaches the counterbore, then press on the tip.
        shift = np.clip((i - 10) * 0.05, 0.0, 135.0 + (NIB if reverse else 0.0))
        x = start - shift
        clear = np.clip((i - 1010) * 0.16, 0.0, 18.0) if pinch else 18.0
        for j in range(2):
            d.mocap_pos[j] = np.array([x, offset + (1 - 2 * j) * (1.997 + clear), R]) * 0.001
        d.mocap_pos[2] = (
            np.array(
                [
                    x + HALF + (0.0 if reverse else NIB) + 0.497 + max(0.0, (2800 - i) * -0.03),
                    offset,
                    R,
                ]
            )
            * 0.001
        )
        mj.mj_step(m, d)
        if i % 4 == 3:
            mj.mj_forward(m, d)
            out = scene.measure(m, d, 0.002)
            if verbose and i % 400 == 3:
                print(
                    i,
                    np.round(relative(d, "barrel", "cartridge")[0], 3),
                    np.round(d.body("barrel").xpos * 1000, 2),
                    round(out["tilt_deg"], 2),
                    [k for k, v in out.items() if v is True],
                )
            seen.update(k for k, v in out.items() if v is True)
            assert not d.warning.number.any() and not np.any(d.qfrc_applied)
    print(offset, reverse, pinch, seen, out)
    return out, seen


if __name__ == "__main__":
    aligned, events = simulate()
    assert aligned["success"] and aligned["released"] and abs(aligned["insertion_mm"] - 131.0) < 0.1
    assert {"gripped", "entered", "fed", "seated"} <= events
    for kwargs in (dict(offset=3.0), dict(reverse=True), dict(pinch=False)):
        _, events = simulate(**kwargs)
        assert not {"success", "fed", "entered"} & events, kwargs
    for seed in range(512):
        a = Refill(seed)
        assert a.layout == Refill(seed).layout
        assert np.linalg.norm(np.diff(a.layout["xy_mm"], axis=0)) > FRONT + HALF + 12
