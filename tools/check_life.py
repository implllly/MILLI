"""Engineering checks for MILLI Everyday. No training and no policy leaderboard."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import milli_sim
from engine.milli_robots import resolve


def rejected(call, exception=ValueError):
    try:
        call()
    except exception:
        return
    raise AssertionError(f"expected {exception.__name__}")


def cameras(e):
    # At the nominal sample, the pinch center must be in the corresponding
    # wrist frustum. Visibility under contact is tested separately in images.
    ports = e.rig.cameras
    result = {}
    for arm, key in zip(e.arms, e.rig.keys[1:], strict=True):
        assert key in ("wrist", arm.side+"_wrist")
        v = ports[key]
        p = e.d.site_xpos[arm.tcp]
        x, y, z = e.d.cam_xmat[v.camera_id].reshape(3, 3).T @ (p-e.d.cam_xpos[v.camera_id])
        fx, fy, cx, cy = v.K640
        u, w = cx-fx*x/z, cy+fy*y/z
        assert z < 0 and 0 <= u < 640 and 0 <= w < 480, (key, u, w)
        result[key] = [round(float(u), 1), round(float(w), 1)]
    return result


def controls(case, seed):
    from precisionbench.catalog import hold
    from precisionbench.core import fingerprint
    for mode in ("joint", "pose_base", "delta_base", "delta_tool"):
        env = case.open("proprio", mode, hz=50, horizon=2)
        try:
            first, _ = env.reset(seed=seed)
            sig = fingerprint(first)
            manifest = env.manifest
            assert env.observation_space.contains(first)
            assert "qpos" not in first and "images" not in first
            rejected(env.render, RuntimeError)
            assert env.control_hand == env.interface().control_hand
            n = len(env.arms)
            for i, arm in enumerate(env.arms):
                q = first["q"].reshape(n, -1)[i]
                xyz, _ = env.forward(q, side=arm.side if n > 1 else None)
                np.testing.assert_allclose(xyz, first["tcp"].reshape(n, 7)[i, :3])
            first["q"][:] = 0  # the controller must never own a live MuJoCo view
            assert fingerprint(env.reset(seed=seed)[0]) == sig
            assert env.manifest == manifest
            a = hold(env._signals(), mode)
            q, v, ctrl, t = (env.d.qpos.copy(), env.d.qvel.copy(), env.d.ctrl.copy(), env.d.time)
            rejected(lambda: env.step(a[:-1]))
            rejected(lambda: env.step(a*np.nan))
            if mode == "pose_base":
                invalid = a.copy()
                invalid[-5:-1] = 0.
                invalid[:3] = 1.3
                rejected(lambda: env.step(invalid))
                far = a.copy()
                # Only the last arm fails. The other arm must not move, even
                # when the first gripper command would have changed its target.
                far[7] = 0.
                far[-8:-5] = 1.3
                obs, reward, done, cut, info = env.step(far)
                assert reward == -1 and done and not cut and not info
                assert env.report()["fault"] == "unreachable_pose"
                assert env.report()["ticks"] == 0 and fingerprint(obs) == sig
                rejected(lambda: env.step(a), RuntimeError)
            assert env.d.time == t and np.array_equal(ctrl, env.d.ctrl)
            assert np.array_equal(q, env.d.qpos) and np.array_equal(v, env.d.qvel)
            if mode == "pose_base":
                env.reset(seed=seed)
                assert not env.report()["fault"]
            env.step(a)
            assert np.max(np.abs(ctrl-env.d.ctrl)) < .001
            _, reward, done, cut, _ = env.step(a)
            assert cut and not reward and not done
            rejected(lambda: env.step(a), RuntimeError)
            env.reset()
            assert env.manifest["seed"] != seed
        finally:
            env.close()
    rejected(lambda: case.open("proprio", views="review"))
    rejected(lambda: case.open("proprio", posture="grasped"))
    # Explicitly privileged access must still be opt-in.
    e = case.open("state")
    try:
        rejected(lambda: e.reset(seed=-1))
        s, _ = e.reset(seed=seed)
        assert all(k in s for k in ("qpos", "qvel", "body_xyz", "body_xyzw"))
        assert e.observation_space.contains(s)
    finally:
        e.close()


def stationary(case, seed, pictures):
    from precisionbench.catalog import hold
    see = pictures is not None
    e = case.open("rgb_proprio" if see else "proprio", hz=50, horizon=2,
                  stride=2, samples=4, width=320)
    try:
        e.prepare(seed)
        port = e.interface()
        obs, info = e.reset(seed=seed)
        assert not info and e.observation_space.contains(obs)
        assert set(obs).isdisjoint({"qpos", "qvel", "body_xyz", "body_xyzw", "layout", "metrics"})
        assert e.m.ncam == len(case.cameras)
        assert tuple(e.rig.keys) == case.cameras and "review" not in e.rig.keys
        if hasattr(e.scene, "object_roots"):
            # Each prop has a free root, and only arm joints have actuators.
            import mujoco as mj
            assert e.scene.object_roots
            for root in e.scene.object_roots:
                link = e.m.body(root)
                assert link.parentid[0] == 0 and link.jntnum[0] == 1
                assert e.m.jnt_type[link.jntadr[0]] == mj.mjtJoint.mjJNT_FREE
            assert e.m.nu == sum(len(a.chain.joints) for a in e.arms)
            assert not np.any(e.d.xfrc_applied) and not np.any(e.d.qfrc_applied)
        uv = cameras(e)
        if see:
            from PIL import Image
            assert tuple(obs["images"]) == port.cameras == case.cameras
            frame = e.render()
            assert np.array_equal(frame, obs["images"][port.cameras[0]])
            frame[:] = 0
            assert np.array_equal(e.render(), obs["images"][port.cameras[0]])
            assert len(set(x.tobytes() for x in obs["images"].values())) == len(case.cameras)
            for name, img in obs["images"].items():
                assert img.shape == (240, 320, 3) and img.dtype == np.uint8
                assert img.std() > 6 and 4 < img.mean() < 251, (case, name, "blank")
                Image.fromarray(img).save(pictures/f"{case.arm}_{case.task[5:]}_{name}.png")
            rejected(lambda: e.rig.validate({**obs["images"], "review": None}, 320))
            from milli_living.replay import review_pose
            pose = ((.5, -.5, .6), (.3, 0., .1), 50.) if hasattr(e.scene, "object_links") else e.scene.review()
            rejected(lambda: e.renderer.frame(e.d, review_pose(*pose)))
        next_obs, r, done, cut, _ = e.step(hold(obs))
        assert not (r or done or cut)
        if see:
            assert next_obs["exposure_s"][0] == 0.
            for name, image in obs["images"].items():
                assert np.array_equal(image, next_obs["images"][name])
        else:
            assert not port.cameras and "images" not in next_obs
        assert not e.report()["success"]
        return dict(task=case.task, arm=case.arm, action_dim=len(port.low), wrist_tcp_uv640=uv,
                    cameras=case.cameras, images_checked=see)
    finally:
        e.close()


def execute(case, seed, fault):
    from milli_living.reference import example
    from engine.milli_robots.motion import ReachError
    e = case.open("proprio", hz=50)
    try:
        e.prepare(seed)
        try:
            plan = example(e, fault)
        except ReachError as exc:
            return dict(fault=fault, planned=False, reason=str(exc))
        e.reset(seed=seed)
        for x in plan.commands:
            _, r, done, cut, _ = e.step(x)
            if done or cut:
                break
        verdict = e.report()
        assert r == float(verdict["success"])
        if fault and verdict["success"]:
            raise AssertionError(f"fault {fault} passed on {case}")
        return dict(fault=fault, planned=True, steps=e.ticks, sides=plan.side, metrics=verdict)
    finally:
        e.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--arm", action="append", help="One platform. Repeat to select more.")
    p.add_argument("--include-expansion", action="store_true",
                   help="Also check the opt-in tasks (reference examples remain limited to the six)")
    p.add_argument("--include-tianji", action="store_true", help="Include Tianji (already enabled by default)")
    p.add_argument("--seed", type=int, default=4)
    p.add_argument("--examples", action="store_true", help="Execute one reference and AC-One negatives")
    p.add_argument("--images", type=Path, help="Render and validate the mounted reset images")
    p.add_argument("--output", type=Path, help="Write JSON to a new file")
    args = p.parse_args()
    pictures = args.images.resolve() if args.images else None
    dest = args.output.resolve() if args.output else None
    if dest and dest.exists():
        raise FileExistsError(dest)
    if pictures:
        pictures.mkdir(parents=True)
    rows = []
    with milli_sim.session():
        import mujoco
        from milli_living import EXPANSION, PLATFORMS, TASKS, VERSION, task
        arms = args.arm or [a for a in PLATFORMS if args.include_tianji or not resolve(a).options.get("optional")]
        for robot in arms:
            names = tuple(TASKS) + (EXPANSION if args.include_expansion else ())
            names = [k for k in names if resolve(robot).accepts("everyday", k)]
            if not names:
                if args.arm:
                    raise ValueError(f"no selected Everyday tasks for {robot}")
                continue
            controls(task(names[0], robot), args.seed)
            for name in names:
                case = task(name, robot)
                item = stationary(case, args.seed, pictures)
                if args.examples and name in TASKS:
                    item["reference"] = execute(case, args.seed, "")
                    if robot == "ac":
                        item["negative"] = execute(case, args.seed, case.faults[0])
                rows.append(item)
                status = item.get("reference", {}).get("metrics", {}).get("success")
                print(robot, name, "interface OK", "reference", status, file=sys.stderr, flush=True)
        report = dict(version=VERSION, seed=args.seed, simulator=mujoco.__version__,
                      reference_hz=50, examples=args.examples, rows=rows)
    if dest:
        with dest.open("x", encoding="utf-8") as f:
            json.dump(report, f, allow_nan=False, indent=2)
    print(f"Checked {len(rows)} task and robot pairs")


if __name__ == "__main__":
    main()
