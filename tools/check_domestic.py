"""Regression checks for the household prototypes, independent of published scores.

Example: bash milli python tools/check_domestic.py --seeds 3 --arms ac piper
Use --include-leaf to also check the balcony and its breakable plant nodes.
"""

import argparse
import json
import sys
import xml.etree.ElementTree as ET

import numpy as np

import milli_sim

DOOR = "life/door-key"
TABLE = {
    "life/lockbox",
    "life/laptop-power",
    "life/laptop-usbc",
    "life/remote",
    "life/keycap",
    "life/refill",
    "life/change-refill",
    "life/bottle",
    "life/shirt-button",
    "life/zip-bag",
    "life/ear-tip",
}
LEAF = "life/yellow-leaf"


def inventory():
    from milli_living import TASKS
    from milli_living.domestic import SCENES
    from milli_living.expansion import catalog

    rows = catalog()["tasks"]
    assert set(SCENES) == TABLE | {LEAF, DOOR}
    assert len(TASKS) == 6 and set(TASKS).isdisjoint(rows)
    assert set(rows) == set(SCENES)
    for name, row in rows.items():
        assert row["status"] == "prototype" and row["runnable"]
        assert (milli_sim.ROOT / row["source"]).is_file(), name


def drawing(name, seed):
    """Check standalone MJCF before adding the platform's own links and constraints."""
    from milli_living.domestic import assemble, resolve
    from engine.milli_robots.signals import plain

    scene = resolve(name)(seed)
    root = ET.fromstring("<mujoco><worldbody/></mujoco>")
    assemble(scene, root)
    floor = {LEAF: "balcony/floor", DOOR: "entry/floor"}.get(name, "desk/top")
    world = root.find("worldbody")
    (surface,) = world.findall("geom")
    assert surface.get("name") == floor and surface.get("type") == "box"
    z = float(surface.get("pos").split()[2])
    half_height = float(surface.get("size").split()[2])
    assert abs(z + half_height) < 1e-9, (name, "raised surface")
    assert not root.findall("actuator/*") and not root.findall("tendon/*")
    assert all(b.get("mocap", "false") == "false" for b in world.iter("body"))
    constraints = root.findall("equality/*")
    if name == DOOR:
        assert len(constraints) == 2
        assert all(
            c.tag == "connect"
            and (c.get("body1"), c.get("body2")) in (("rod-1", "bolt-1"), ("rod1", "bolt1"))
            for c in constraints
        )
        assert scene.object_roots == ("carcase", "key")
    elif name == LEAF:
        assert constraints and all(
            c.tag in ("weld", "connect")
            and all(c.get(k) in scene.object_links for k in ("body1", "body2"))
            for c in constraints
        )
    else:
        assert not constraints, (name, "external constraint")
    if name == "life/zip-bag":
        assert scene.object_roots == ("pouch",)
        assert len(world.findall(".//body/joint[@type='slide']")) == 17 * 4
    elif name == "life/shirt-button":
        assert scene.object_roots == ("shirt",)
        assert {"facing", "band", "button", "lip-1", "lip1"} <= set(scene.object_links)
        assert len(world.findall(".//body/joint[@type='slide']")) == 2
    elif name == "life/change-refill":
        assert scene.object_roots == ("barrel", "cartridge", "spent")
    else:
        assert len(scene.object_roots) >= 2
    poses = tuple((b.get("pos"), b.get("quat")) for b in world.findall("body"))
    return plain(scene.layout), poses, floor


def check_mobile(env):
    """Lift an independent copy with uniform external acceleration for 20 ms.

    Apply the same acceleration to every object link, including leaves. A welded
    plant remains intact. The actual episode never receives any external loads.
    """
    import mujoco as mj

    m, d = env.m, env.d
    roots = [m.body(n).id for n in env.scene.object_roots]
    links = [m.body(n).id for n in env.scene.object_links]
    for body in roots:
        assert m.body_parentid[body] == 0 and m.body_mocapid[body] == -1
        assert m.body_jntnum[body] == 1 and m.body_mass[body] > 0.0
        joint = m.body_jntadr[body]
        assert m.jnt_type[joint] == mj.mjtJoint.mjJNT_FREE and not m.jnt_limited[joint]
    assert not np.any(d.xfrc_applied[links]) and not np.any(d.qfrc_applied)
    probe = mj.MjData(m)
    probe.qpos[:] = d.qpos
    probe.qvel[:] = d.qvel
    probe.ctrl[:] = d.ctrl
    probe.eq_active[:] = d.eq_active
    reference = mj.MjData(m)
    reference.qpos[:] = d.qpos
    reference.qvel[:] = d.qvel
    reference.ctrl[:] = d.ctrl
    reference.eq_active[:] = d.eq_active
    probe.xfrc_applied[links, 2] = 3.0 * 9.81 * m.body_mass[links]
    mj.mj_step(m, probe, round(0.020 / m.opt.timestep))
    mj.mj_step(m, reference, round(0.020 / m.opt.timestep))
    mj.mj_forward(m, reference)
    mj.mj_forward(m, probe)
    # A swinging stem may also move down in the unperturbed trajectory.
    rise = 1000.0 * (probe.xpos[roots, 2] - reference.xpos[roots, 2])
    assert not probe.warning.number.any() and np.all(rise > 0.5), (env.scene.object_roots, rise)
    return float(min(rise))


def projected_margin(env):
    """Distance from interaction points to the native 640 x 480 image edges.

    This is a frustum check only. Parts can still occlude each other.
    """
    from milli_living.domestic import focus_points

    q = env.rig.cameras["head"].sample(env.d)
    fx, fy, cx, cy = q["K"]
    local = (np.array(focus_points(env)) - q["xyz"]) @ np.asarray(q["R"])
    x, y, z = local.T
    assert np.all(z < -0.01), (env.task.task, env.task.arm, z)
    u, v = cx - fx * x / z, cy + fy * y / z
    return float(np.minimum.reduce([u, v, 640.0 - u, 480.0 - v]).min())


def stationary(case, seed, layout, floor):
    from precisionbench.catalog import hold

    # Exceed every prototype's release dwell. A stationary robot must time out.
    env = case.open("proprio", "joint", hz=50, horizon=15)
    try:
        obs, info = env.reset(seed=seed)
        assert env.manifest["seed"] == seed and env.manifest["placement"] == layout
        assert not info and env.observation_space.contains(obs)
        assert {"layout", "metrics", "qpos", "qvel", "body_xyz"}.isdisjoint(obs)
        assert env.m.geom(floor).bodyid[0] == 0
        margin = projected_margin(env)
        assert margin > 0.0, ("head margin px", case.task, case.arm, seed, margin)
        links = {env.m.body(key).id for key in env.scene.object_links}

        def without_assist():
            # No robot link should act as a support, including for the flexible cable.
            for pair in env.d.contact.geom:
                a, b = env.m.geom_bodyid[pair]
                if min(a, b) > 0:
                    assert (a in links) == (b in links), (
                        "initial robot contact",
                        case.task,
                        case.arm,
                        seed,
                        [(env.m.body(env.m.geom_bodyid[i]).name, env.m.geom(i).name) for i in pair],
                    )

        without_assist()
        assert not env.report()["success"]
        action = hold(obs)
        for tick in range(env.protocol.horizon):
            _, reward, done, cut, _ = env.step(action)
            without_assist()
            assert not (reward or done or env.report()["success"])
            assert cut == (tick == env.protocol.horizon - 1)
        if case.task == LEAF:
            metrics = env.report()
            assert not (metrics["detached"] or metrics["damaged"] or metrics["green_lost"])
        if case.task == "life/shirt-button":
            metrics = env.report()
            assert not (metrics["damaged"] or metrics["entered"] or metrics["through"]), metrics
        if case.task == "life/change-refill":
            metrics = env.report()
            assert not (metrics["gripped"] or metrics["withdrawn"] or metrics["put_aside"])
            assert (
                abs(metrics["spent_tail_x_mm"] + 81.0) < 0.1
                and metrics["spent_tail_radial_mm"] < 0.46
            )
        return check_mobile(env), margin
    finally:
        env.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=2, help="Number of seeds starting at zero")
    parser.add_argument("--arms", nargs="+", help="Space-separated platform names, e.g. ac piper")
    parser.add_argument("--include-leaf", action="store_true", help="Include the balcony plant")
    parser.add_argument(
        "--tasks", nargs="+", help="Select a subset of tasks (overrides --include-leaf)"
    )
    args = parser.parse_args()
    if not 1 <= args.seeds <= 2**32:
        parser.error("--seeds must be between 1 and 2**32")
    with milli_sim.session():
        import mujoco as mj
        from milli_living import PLATFORMS, task

        arms = args.arms or [a for a in PLATFORMS if a != "tianji"]
        if set(arms) - set(PLATFORMS) or len(set(arms)) != len(arms):
            parser.error(f"choose distinct platform names from {PLATFORMS}")
        inventory()
        tasks = sorted(TABLE | {DOOR}) + ([LEAF] if args.include_leaf else [])
        if args.tasks:
            tasks = ["life/" + key.removeprefix("life/") for key in args.tasks]
            if len(set(tasks)) != len(tasks) or not set(tasks) <= (TABLE | {DOOR, LEAF}):
                parser.error("choose distinct household tasks from life prototypes")
        count, minimum, border = 0, float("inf"), float("inf")
        for name in tasks:
            previous = drawing(name, args.seeds % 2**32)
            for seed in range(args.seeds):
                sample = drawing(name, seed)
                assert sample == drawing(name, seed), (name, seed, "non-reproducible")
                assert sample[0] != previous[0] and sample[1] != previous[1], (name, seed, "frozen")
                previous = sample
                for arm in arms:
                    print(name, arm, seed, file=sys.stderr, flush=True)
                    rise, margin = stationary(task(name, arm), seed, sample[0], sample[2])
                    border = min(border, margin)
                    minimum = min(minimum, rise)
                    count += 1
        print(
            json.dumps(
                dict(
                    mujoco=mj.__version__,
                    tasks=tasks,
                    arms=arms,
                    seeds=args.seeds,
                    episodes=count,
                    blocked=[],
                    idle_successes=0,
                    min_head_margin_px=round(border, 2),
                    initial_robot_contacts=0,
                    min_probe_rise_mm=round(minimum, 4),
                ),
                allow_nan=False,
            )
        )


if __name__ == "__main__":
    main()
