"""Shirt contact regression and isolated observer samples, not a policy replay."""

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.domestic import assemble
from milli_living.parts import body, table
from milli_living.shirt import CLOTH, GAP, HUB_Z, THREAD_R, Shirt


def bench(seed, probe=False, local=False):
    root = ET.fromstring(
        '<mujoco><compiler angle="radian"/>'
        '<option timestep=".0005" integrator="implicitfast" '
        'cone="elliptic" impratio="12" iterations="42" tolerance="1e-10"/>'
        "<worldbody/></mujoco>"
    )
    scene = Shirt(seed)
    if local:
        # Detach only the marked test patches for an isolated slit gauge.
        world = root.find("worldbody")
        table(world)
        scene.plackets(
            body(world, "band", (350, 0, 0.56), free=True),
            body(world, "facing", (420, 0, 0.56), free=True),
        )
    else:
        assemble(scene, root)
        assert scene.object_roots == ("shirt",)
    if probe:
        # A separate free sphere samples the pad-contact predicate only in
        # the observer tests. It never appears in the dynamic drops or reset.
        tip = ET.SubElement(root.find("worldbody"), "body", name="sample", pos="0 0 .1")
        ET.SubElement(tip, "freejoint", name="sample/free")
        ET.SubElement(
            tip, "geom", type="sphere", size=".002", mass=".003", contype="16", conaffinity="6"
        )
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    if not local:
        scene.initial(m, d)
    arms = [SimpleNamespace(pads=(m.body("sample").id,))] if probe else []
    scene.bind(m, d, arms)
    assert m.neq == 0 and m.nu == 0
    assert m.body_geomnum[0] == 1 and m.geom(0).name == "desk/top"
    for name in ("band/free", "facing/free") if local else ("shirt/free",):
        assert m.joint(name).type[0] == mj.mjtJoint.mjJNT_FREE
    return scene, m, d


def place(m, d, key, mm):
    i = int(m.joint(key + "/free").qposadr[0])
    d.qpos[i : i + 3] = np.asarray(mm) * 0.001
    d.qpos[i + 3 : i + 7] = (1.0, 0.0, 0.0, 0.0)


def drop(dx):
    # From an initial height, let both free panels evolve under gravity.
    scene, m, d = bench(17, local=True)
    place(m, d, "band", (350.0, 0.0, CLOTH / 2 + 0.03))
    place(m, d, "facing", (350.0 + dx, 0.0, 12.0))
    hit, peak = False, 0.0
    for _ in range(180):
        mj.mj_step(m, d, 4)
        mj.mj_forward(m, d)
        out = scene.measure(m, d, 0.002)
        assert not d.warning.number.any() and np.isfinite(d.qpos).all()
        assert not out["touched"] and not out["entered"] and not out["success"]
        for i, j in d.contact.geom:
            hit |= (
                i == scene.disc
                and m.geom_bodyid[j] in scene.lips
                or j == scene.disc
                and m.geom_bodyid[i] in scene.lips
            )
        peak = max(peak, *out["fold_deg"])
    print(f"drop offset {dx:g} mm, button-lip contact {bool(hit)}, peak fold {peak:.2f} deg")
    return hit


def observer():
    # Independent prescribed samples isolate the scoring state machine.
    # No interpolation between these poses or motion feasibility is claimed.
    scene, m, d = bench(17, probe=True, local=True)

    def sample(disc_z, touch=False, fold=0.0, angle=0.0, dt=0.002):
        mj.mj_resetData(m, d)
        z = CLOTH / 2 + 0.03
        height = z + CLOTH / 2 + HUB_Z * math.cos(angle) - disc_z
        place(m, d, "band", (350.0, 0.0, z))
        place(m, d, "facing", (350.0, 0.0, height))
        d.qpos[scene.fold] = fold
        d.qpos[int(m.joint("button/sewn").qposadr[0])] = angle
        if touch:
            place(m, d, "sample", (350.0, 25.0, height + CLOTH / 2 + 1.98))
        mj.mj_forward(m, d)
        return scene.measure(m, d, dt)

    # Starting with the button already above a centred slit must not count.
    flat = sample(2.15, dt=0.25)
    assert not flat["through"] and not flat["success"]
    assert min(d.contact.dist, default=0.0) >= -1e-7, "shank intersects resting slit"
    entry = sample(-2.5, touch=True, fold=-0.16)
    assert entry["touched"] and entry["entered"] and not entry["through"], entry
    blocked = sample(1.40, dt=0.25)
    assert blocked["disc_low_mm"] < CLOTH / 2
    assert not blocked["through"] and not blocked["success"], blocked
    held = sample(2.15, touch=True, dt=0.25)
    assert held["retained"] and not held["released"] and not held["success"], held
    assert not sample(2.15, dt=0.15)["success"]
    assert not sample(1.40, dt=0.15)["retained"]
    assert not sample(2.15, dt=0.15)["success"]
    assert sample(2.15, dt=0.06)["success"]
    # Severe interpenetration invalidates the entire attempt. A later
    # undamaged-looking pose cannot restore credit.
    scene, m, d = bench(17, probe=True, local=True)
    assert sample(-2.5, touch=True, fold=-0.16)["entered"]
    blocked = sample(2.15, angle=0.21, dt=0.25)
    assert blocked["disc_low_mm"] < CLOTH / 2 and blocked["damaged"]
    assert not blocked["through"] and not blocked["success"]
    assert not sample(2.15, dt=0.25)["success"]
    print(
        "observer samples: pre-seat, low edge, tilt, damage, hold and interrupted release checked"
    )


def main():
    assert GAP > 2 * THREAD_R
    starts = set()
    for seed in range(512):
        layout = Shirt(seed).layout
        assert layout == Shirt(seed).layout
        starts.add(layout["draped"])
        if layout["draped"]:
            assert max(map(abs, layout["spread_rad"])) < 0.029
        else:
            assert 0.16 < min(layout["spread_rad"]) < max(layout["spread_rad"]) < 0.30
    assert starts == {False, True}
    for seed in range(16):
        scene, m, d = bench(seed)
        mj.mj_forward(m, d)
        assert d.ncon == 0, "fold begins in penetration"
        mj.mj_step(m, d, 200)
        mj.mj_forward(m, d)
        out = scene.measure(m, d, 0.0)
        assert not out["success"] and not out["through"] and not out["damaged"]
        mj.mj_step(m, d, 600)
        mj.mj_forward(m, d)
        assert not d.warning.number.any() and not scene.measure(m, d, 0.2)["success"]
        assert max(abs(d.qvel)) < 0.02, (seed, max(abs(d.qvel)))
    # A whole garment can rest with the upper button threaded and the next
    # placket section folded over the lower button. Initialise only this
    # fixture in that pose, leave all cloth joints free, and confirm that
    # no episode credit is possible without the contact sequence.
    scene, m, d = bench(4)
    for key, value in zip(
        ("band/spread", "facing/spread", "facing/roll-seam", "facing/seam", "facing/tail/crease"),
        (-scene.spreads[0], -scene.spreads[1], 0.031, -0.031, 0.105),
    ):
        d.joint(key).qpos[:] = value
    mj.mj_forward(m, d)
    assert min(d.contact.dist, default=0.0) >= -1.0e-7
    mj.mj_step(m, d, 1200)
    mj.mj_forward(m, d)
    out = scene.measure(m, d, 0.6)
    assert not out["success"] and not out["entered"]
    assert max(abs(x) for x in out["offset_mm"][:2]) < 0.05
    assert out["disc_low_mm"] > CLOTH / 2 and max(abs(d.qvel)) < 0.02
    print("connected shirt, upper button through, no credit at reset", out)
    assert drop(0.0) and not drop(50.0)
    observer()


if __name__ == "__main__":
    main()
