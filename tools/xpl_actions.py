"""Read validated MILLI M3 demonstrations and map AC-One targets to the MILLI TCP."""
import hashlib
import json

import numpy as np
from scipy.spatial.transform import Rotation

from milli_eval.common import TASKS, fingerprint, load, require, sha
from milli_sim import environment


# The two handoff tasks require a grouped split by reference_case.
M3 = {TASKS[i]: f"{i:02}" for i in (4, 5, 8)}
M3_CATALOG = "catalog/eligible.jsonl"
VIEWS = ("head", "left_wrist", "right_wrist")


def canonical_task(name):
    if name.isdecimal() and 0 < int(name) < len(TASKS):
        return TASKS[int(name)]
    return name.removeprefix("life/")


def m3_items(source, task, catalog):
    require(task in M3, "single6 requires m3-insert (04), m3-drive (05) or m3-cycle (08)")
    summary = load(source / "catalog/summary.json")
    require(hashlib.sha256(catalog).hexdigest() == summary["sha256"], "stale M3 catalog")
    rows = [r for r in map(json.loads, catalog.splitlines()) if r["task"] == M3[task]]
    require(len(rows) == summary["counts"][M3[task]], "incomplete M3 catalog")
    items = []
    for row in rows:
        require(row["group"] == "m3" and row["hand"] == "R" and row["fps"] == 30
                and row["commit"] == summary["commit"], "unexpected M3 recording")
        items.append(dict(task=task, hand="right", seed=row["seed"], n_frames=row["frames_per_view"],
                          layout_id=row["layout_sha256"], quality_sha256=row["sha256"][row["quality"]]))
    return items, rows


def m3_trajectory(source, item, row):
    """Return measured and commanded right-arm positions on the exact 10 Hz grid."""
    task, seed = M3[item["task"]], item["seed"]
    base = source / "industrial/m3" / task
    raw, videos = (base / folder / str(seed) for folder in ("raw", "videos"))
    qa = base / "qa" / f"{seed}.json"
    trace = raw / "trace.npz"
    paths = [trace, raw / "result.json", qa, videos / "metadata.json",
             *(videos / (v + ".mp4") for v in VIEWS)]
    for path in paths:
        require(sha(path) == row["sha256"][path.relative_to(source).as_posix()],
                f"digest mismatch: {path}")
    result, quality, meta = load(raw / "result.json"), load(qa), load(videos / "metadata.json")
    require(result["strict"] and result["accepted"] and not result["fault"]
            and quality["trace_checks"] and quality["pass_obstruction"] and meta["complete"]
            and result["seed"] == quality["seed"] == meta["seed"] == seed
            and result["task_number"] == quality["number"] == meta["task"] == int(task)
            and result["trace_sha256"] == quality["trace_sha256"] == meta["trace_sha256"]
            == row["sha256"][trace.relative_to(source).as_posix()]
            and fingerprint(result["layout"]["placement"]) == item["layout_id"],
            "invalid M3 provenance")
    require(result["hand"] == "R" and result["robot"] == "ac" and result["posture"] == "ready"
            and result["command_hz"] == 1000 and result["clock_hz"] == 8000
            and result["fps"] == meta["fps"] == 30 and meta["resolution"] == [640, 480]
            and set(meta["views"]) == set(VIEWS), "M3 protocol mismatch")
    m, n = item["n_frames"], result["steps"]
    require(n > 0 and m == meta["samples"] == result["samples"] == n * 30 // 1000 + 1,
            "incorrect M3 duration")
    views = {k: dict(n_frames=v["frames"], fps=v["fps"], height=480, width=640)
             for k, v in meta["views"].items()}
    with np.load(trace, allow_pickle=False) as f:
        exposure = np.rint(np.arange(m) * 8000 / 30) / 8000
        require(np.array_equal(f["time"], np.arange(m) / 30)
                and np.allclose(f["sim_time"], exposure, atol=1e-7, rtol=0), "incorrect M3 clock")
        q, native = f["qpos"], f["qpos_1khz"]
        motor, command = f["motor"], f["actions_joint_1khz"]
    require(q.shape == (m, 22) and native.shape == (n+1, 22)
            and motor.shape == (n, 8) and command.shape == (n, 7)
            and np.isfinite(command).all() and np.isfinite(q).all()
            and np.array_equal(command[:, :6], motor[:, :6])
            and np.array_equal(command[:, 6], motor[:, 6:8].sum(axis=1)), "invalid M3 trace")
    # Some videos include a terminal sample. It has no target.
    start = np.arange(0, n, 100)
    measured = q[3 * np.arange(len(start))]
    require(np.array_equal(measured, native[start]), "M3 exposure / state mismatch")
    state = np.column_stack((measured[:, :6], measured[:, 6:8].sum(axis=1)))
    action = command[np.minimum(start + 99, n - 1)]
    return videos, result["instruction"], views, state, action, result["layout"]


def _tcp(joints, forwards):
    """MILLI FK returns metres and a rotation matrix. XPolicyLab stores wxyz."""
    blocks = joints.reshape(len(joints), len(forwards), 7)
    result = np.empty((*blocks.shape[:2], 8), dtype=np.float64)
    for arm, forward in enumerate(forwards):
        for i, row in enumerate(blocks[:, arm]):
            xyz, matrix = forward(row[:6])
            result[i, arm, :3] = xyz
            result[i, arm, 3:7] = np.roll(Rotation.from_matrix(matrix).as_quat(), 1)
    result[:, :, 7] = blocks[:, :, 6]
    return result.reshape(len(joints), -1)


def controller_targets(item, state, action, action_type, *, layout=None, tcp=None, model_sha=None):
    """Validate the reset and map *targets*, not future observations, via native FK."""
    single = item["task"] in M3
    key = int(M3[item["task"]]) if single else "life/" + item["task"]
    opts = dict(posture="ready", hand="right") if single else {}
    with environment(key, arm="ac", command="joint", observation="proprio", hz=50, **opts) as (_, env):
        obs, _ = env.reset(seed=item["seed"])
        port = env.interface()
        require(port.control_hand == ("right" if single else "both")
                and (action >= port.low).all() and (action <= port.high).all(),
                "source hand or command bounds differ from MILLI")
        reset = np.column_stack((obs["q"].reshape(-1, 6), obs["gripper"])).ravel()
        np.testing.assert_allclose(state[0], reset, rtol=0, atol=1e-8)
        if single:
            require(fingerprint(env.manifest) == fingerprint(layout), "M3 layout differs from source")
            # Servo.forward accounts for the tool site, TCP_AXES and base_link.
            forwards = [env.native.servo.forward]
        else:
            require(env.manifest["model_sha"] == model_sha
                    and [a.side for a in env.arms] == ["left", "right"], "Everyday rig mismatch")
            # Everyday's public pose_base uses its own world-space Arm.at transform.
            forwards = [a.at for a in env.arms]
        if action_type == "joint":
            return state, action
        measured = _tcp(state, forwards)
        target = _tcp(action, forwards)
        reference = obs["tcp"][None] if single else tcp
        expected = reference.reshape(len(reference), len(forwards), 7)
        actual = measured[:len(reference)].reshape(len(reference), len(forwards), 8)
        np.testing.assert_allclose(actual[..., :3], expected[..., :3], rtol=0, atol=1e-8)
        xyzw = np.roll(actual[..., 3:7], -1, axis=-1)
        # A quaternion and its negative represent the same rotation.
        np.testing.assert_allclose(abs((xyzw * expected[..., 3:]).sum(-1)), 1., rtol=0, atol=1e-8)
        actual[..., 3:7] = np.roll(expected[..., 3:], 1, axis=-1)
        require(np.isfinite(target).all() and (abs(target.reshape(-1, 8)[:, :3]) <= 1.4).all(),
                "invalid pose_base target")
        return measured, target
