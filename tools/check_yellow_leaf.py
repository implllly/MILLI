"""Offline ablation checks for the experimental yellow-leaf mechanism."""

import argparse
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.canopy import AREA, INTERNODE, LENGTH, ORGANS, WIDTH, surfaces, vines
from milli_living.plant_pot import HEIGHT, SOIL_Z, TOP_RADIUS, cavity
from milli_living.roster import DT
from milli_living.yellow_leaf import YellowLeaf


def check_dimensions():
    assert (LENGTH, WIDTH, AREA, INTERNODE) == (136.0, 92.0, 8120.0, 59.0)
    for stem in vines():
        assert np.allclose(np.linalg.norm(np.diff(stem, axis=0), axis=1), INTERNODE)
        # A stem and its parent pot share a joint. Their collision filtering
        # means the exit over the lip needs a separate geometric check.
        samples = np.vstack([np.linspace(a, b, 128) for a, b in zip(stem, stem[1:])])
        radius = np.linalg.norm(samples[:, :2], axis=1)
        lip = (radius >= cavity(HEIGHT) - 3.0) & (radius <= TOP_RADIUS + 3.0)
        assert np.all(samples[lip, 2] > HEIGHT - SOIL_Z + 3.0), stem
    assert len(surfaces()) == sum(len(v) - 1 for v in vines())
    biggest = max(range(len(ORGANS)), key=lambda i: ORGANS[i][4])
    g = surfaces()[biggest][2]
    # Area of the triangulated sheet, rather than its foreshortened projection.
    a = g[1:, :-1] - g[:-1, :-1]
    b = g[:-1, 1:] - g[:-1, :-1]
    c = g[1:, 1:] - g[:-1, :-1]
    area = sum(np.linalg.norm(np.cross(u, v), axis=-1).sum() / 2 for u, v in ((a, c), (c, b)))
    width = np.linalg.norm(g[:, 0] - g[:, -1], axis=1).max()
    assert abs(width - WIDTH) < 3.0 and abs(area - AREA) < 350.0, (width, area)
    print("largest mesh width (mm), area (mm2)", width, area)


def reset(seed):
    scene = YellowLeaf(seed)
    root = ET.fromstring(
        '<mujoco><compiler autolimits="true"/><option integrator="implicitfast" '
        'cone="elliptic" impratio="12" iterations="42" timestep=".0005"/>'
        "<worldbody/><equality/></mujoco>"
    )
    scene.assemble(root)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(model)
    scene.bind(model, d, ())
    assert model.body("sapling/soil").jntnum[0] == 1
    assert np.all(model.eq_obj1id > 0) and np.all(model.eq_obj2id > 0)
    mj.mj_forward(model, d)
    assert not d.ncon, (seed, d.contact.geom)
    mj.mj_step(model, d, 200)
    mj.mj_forward(model, d)
    initial = scene.measure(model, d, 0.0)
    assert not initial["success"] and not initial["detached"]
    return scene, model, d


def overlap(scene, m, d):
    """AC head, 640x480. Report occlusion of sampled surface points, not pixels."""
    eye = np.array([0.09236579, 0.01225232, 0.34610624])
    axes = np.array(
        [
            [-0.01299329, 0.48263961, -0.87572266],
            [-0.99985766, -0.01569768, 0.00618360],
            [-0.01076236, 0.87567836, 0.48277488],
        ]
    )
    leaf = scene.blades[0]
    grid = surfaces(scene.side, scene.pattern)[0][2][1:-1:2, 1:-1:2].reshape(-1, 3)
    visible = cover = 0
    for vertex in grid:
        p = d.xpos[leaf] + d.xmat[leaf].reshape(3, 3) @ (vertex * 0.001)
        ray = p - eye
        x, y, z = ray @ axes
        if z >= 0 or not (
            0 <= 322.72 - 395.15 * x / z < 640 and 0 <= 240.15 + 394.91 * y / z < 480
        ):
            continue
        gid = np.array([-1], dtype=np.int32)
        mj.mj_ray(m, d, eye, ray / np.linalg.norm(ray), None, 1, -1, gid)
        if gid[0] >= 0:
            first = m.geom_bodyid[gid[0]]
            visible += int(first == leaf)
            cover += int(first in scene.blades[1:])
    return np.array([cover, visible]) / len(grid)


def advance(scene, m, d, steps):
    for _ in range(steps):
        mj.mj_step(m, d, 4)
        mj.mj_forward(m, d)
        metrics = scene.measure(m, d, DT * 4)
        assert not d.warning.number.any() and np.all(np.isfinite(d.qpos))
        assert not metrics["success"]  # no robot grips in this isolated load test
    return metrics


def probe_fingers(gap_mm, seed=4):
    """Isolated contact test. No arm, no assistance or marker in production."""
    from types import SimpleNamespace

    from milli_living.parts import box
    from milli_living.roster import LEFT, PART, add, quat

    scene = YellowLeaf(seed)
    root = ET.fromstring(
        '<mujoco><option timestep=".0005" integrator="implicitfast" '
        'cone="elliptic" impratio="12" iterations="42"/><worldbody/></mujoco>'
    )
    scene.assemble(root)
    # A test-only pair of two-axis, force-limited slides. Both jaws have
    # actual velocity so static friction can transfer a tangential grasp.
    ref, _, snap = reset(seed)
    axis = snap.xpos[ref.blades[0]] - snap.xpos[ref.roots[0]]
    # Place the test pads clear of the neighbouring petiole on cutting 21.
    # The former 57% station clips it before the slides start moving.
    center = snap.xpos[ref.roots[0]] + 0.81 * axis
    axis /= np.linalg.norm(axis)
    normal = np.cross([0, 0, 1], axis)
    normal /= np.linalg.norm(normal)
    orientation = np.column_stack((axis, normal, np.cross(axis, normal)))
    for i in range(2):
        finger = add(
            root.find("worldbody"),
            "body",
            pos=center,
            name=f"pad{i}",
            quat=quat(orientation),
            gravcomp=1.0,
        )
        add(finger, "inertial", pos=(0.0, 0.0, 0.0), mass=0.006, diaginertia=(1e-7, 1e-7, 1e-7))
        for j, q in enumerate(((1, 0, 0), (0, 1, 0))):
            add(finger, "joint", name=f"test{i}/{j}", type="slide", axis=q, damping=0.04)
        box(
            finger,
            f"touch{i}",
            (0, 0, 0),
            (11.0, 5.0, 8.0),
            category=LEFT,
            mask=PART,
            mu=1.1,
            ref=0.0018,
        )
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    scene.bind(m, d, [SimpleNamespace(pads=[m.body(f"pad{i}").id for i in range(2)])])
    pos = np.array([m.joint(f"test{i}/{j}").qposadr[0] for i in range(2) for j in range(2)])
    dof = np.array([m.joint(f"test{i}/{j}").dofadr[0] for i in range(2) for j in range(2)])
    d.qpos[pos] = [0.0, -0.0055, 0.0, 0.0055]
    mj.mj_forward(m, d)
    assert not d.ncon, (seed, d.contact.geom)
    for tick in range(402):
        for sub in range(4):
            time = (tick * 4 + sub) * 0.0005
            gap = max(gap_mm, 6.0 - max(0.0, time - 0.135) * 50.0)
            depart = np.clip((time - 0.261) / 0.321, 0, 1.0)
            stroke = 0.0576 * depart * depart * (3.0 - 2.0 * depart)
            y = 0.001 * (2.5 + gap / 2.0)
            goal = np.array([stroke, -y, stroke, y])
            d.qfrc_applied[dof] = np.clip(
                1650.0 * (goal - d.qpos[pos]) - 5.35 * d.qvel[dof], -2.0, 2.0
            )
            mj.mj_step(m, d)
        mj.mj_forward(m, d)
        metrics = scene.measure(m, d, DT * 4)
        assert not d.warning.number.any()
        if metrics["success"] or (metrics["detached"] and not metrics["grasped_at_rupture"]):
            break
    print(
        "commanded pad gap (mm), captured at rupture, carried (mm), held (s)",
        gap_mm,
        metrics["grasped_at_rupture"],
        metrics["root_gap_mm"],
        metrics["held_s"],
    )
    return metrics


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=12)
    args = parser.parse_args()
    check_dimensions()
    profiles = set()
    # Rejection sampling can change the selected side. Keep all previous seeds
    # and exercise pattern 0 on the opposite side as well.
    for seed in (0, 1, 3, 4, 5, 6, 11, 14, 23):
        s = YellowLeaf(seed)
        profiles.add((s.pattern, s.side))
        pinched = probe_fingers(1.87, seed)
        assert pinched["success"] and not pinched["damaged"], (seed, pinched)
        pushed = probe_fingers(2.4, seed)
        assert not pushed["success"] and not pushed["grasped_at_rupture"]
    assert len(profiles) == 8
    occ = []
    for seed in range(args.seeds):
        scene, m, d = reset(seed)
        metrics = advance(scene, m, d, 150)
        assert not metrics["damaged"] and not metrics["detached"], (seed, metrics)
        occ.append(overlap(scene, m, d))
    assert min(map(min, occ)) > 0.0, occ
    print(
        f"{len(occ)} resets, cover and visible fractions", np.min(occ, axis=0), np.max(occ, axis=0)
    )
    for i in (0, 1):
        scene, m, d = reset(4)
        axis = d.xpos[scene.blades[i]] - d.xpos[scene.roots[i]]
        axis /= np.linalg.norm(axis)
        # Test-only axial loading, never used in the scene or by the agent.
        d.xfrc_applied[scene.roots[i], :3] = axis * (0.55 if i == 0 else 1.35)
        metrics = advance(scene, m, d, 5)
        d.xfrc_applied[:] = 0.0
        metrics = advance(scene, m, d, 20)
        print(i, metrics["detached"], metrics["green_lost"], metrics["damaged"])
        assert metrics["detached"] == (i == 0)
        assert metrics["green_lost"] == i and metrics["damaged"] == (i == 1)
        assert not metrics["grasped_at_rupture"]


if __name__ == "__main__":
    main()
