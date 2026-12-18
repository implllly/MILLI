"""Policy-visible channels shared by registered workcells."""
from dataclasses import dataclass
from functools import lru_cache
import hashlib
import json

import numpy as np
from gymnasium import spaces
from scipy.spatial.transform import Rotation

from .protocol import INTERFACE_VERSION as VERSION


def plain(value):
    """Detach report data and expose the same scalar types in memory and over JSON."""
    if isinstance(value, dict):
        return {k: plain(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [plain(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value


def bounds(arms, mode):
    pairs = []
    for a in arms:
        if mode == "joint":
            lo, hi = a.low, a.high
        elif mode == "pose_base":
            hi = np.array([1.4]*3+[1.]*4)
            lo = -hi
        elif mode in ("delta_base", "delta_tool"):
            hi = np.array([.015]*3+[.14]*3)
            lo = -hi
        else:
            raise ValueError("invalid control mode")
        pairs.append((np.r_[lo, 0.], np.r_[hi, a.chain.gap_max]))
    lo, hi = (np.concatenate(v) for v in zip(*pairs))
    return spaces.Box(lo, hi, dtype=np.float64)


def sensors(model, rig, protocol):
    if not protocol.has_rgb:
        return {}
    scale = protocol.width/640
    details = {}
    for name, view in rig.cameras.items():
        if name not in protocol.cameras:
            continue
        v = view.camera_id
        fx, fy, cx, cy = view.K640
        details[name] = dict(
            mount=view.parent, source=view.calibration,
            size_wh=(protocol.width, protocol.width*3//4),
            fx_fy_cx_cy=(fx*scale, fy*scale, (cx+.5)*scale-.5, (cy+.5)*scale-.5),
            xyz_m=model.cam_pos[v].tolist(),
            xyzw=np.roll(model.cam_quat[v], -1).tolist(),
            axes="camera to mount, +X right, +Y up, -Z forward")
    return details


def vector_obs(arms, d):
    state = {k: [] for k in ("q", "dq", "gripper", "finger_q", "tcp", "target_q", "target_gripper")}
    for a in arms:
        q = d.qpos[a.qpos]
        u = d.ctrl[a.act]
        p, R = a.forward(q[:-2])
        state["q"].extend(q[:-2])
        state["dq"].extend(d.qvel[a.dofs[:-2]])
        state["gripper"].append(a.chain.measure(q[-2:]))
        state["finger_q"].extend(q[-2:])
        state["target_q"].extend(u[:-2])
        state["target_gripper"].append(a.chain.measure(u[-2:]))
        state["tcp"].extend(np.r_[p, Rotation.from_matrix(R).as_quat()])
    return {k: np.asarray(v, dtype=np.float64) for k, v in state.items()}


def observation_space(signals, proto):
    entries = {}
    for key, v in signals.items():
        if key == "instruction":
            entries[key] = spaces.Text(max_length=max(1, len(v)), charset=set(v))
        else:
            entries[key] = spaces.Box(-np.inf, np.inf, v.shape, dtype=np.float64)
    if proto.has_rgb:
        w = proto.width
        entries["images"] = spaces.Dict([
            (k, spaces.Box(0, 255, (w*3//4, w, 3), dtype=np.uint8)) for k in proto.cameras])
        entries["exposure_s"] = spaces.Box(0., np.inf, (1,), dtype=np.float64)
    return spaces.Dict(entries)




@dataclass(frozen=True)
class Interface:
    task: str
    arm: str
    start: str
    hz: int
    horizon: int
    profile: str
    cameras: tuple
    action: str
    chunk: int
    low: tuple
    high: tuple
    calibration: dict
    control_hand: str
    task_id: str
    mounted_sides: tuple
    active_sides: tuple
    robot: str
    version: str = VERSION


@lru_cache(None)
def task_id(task):
    from milli_eval.dimensions import catalog
    if task.startswith("life/"):
        key = task
    else:
        from precisionbench.catalog import BY_NAME, latest
        key = tuple(BY_NAME).index(latest(task))+1
    return next(name for name, spec in catalog().items() if spec["native_id"] == key)


def calibration(model, rig, arms, proto):
    return dict(
        frame="per-arm fixed base, metres, radians, quaternion xyzw",
        sides=[a.side for a in arms],
        joints=[name for a in arms for name in a.chain.joints],
        tcp=[dict(site=model.site(a.tcp).name, mount=a.chain.wrist,
                  xyz_m=a.local.tolist(), xyzw=Rotation.from_matrix(a.axes).as_quat().tolist())
             for a in arms],
        gap_m=[a.chain.gap_max for a in arms],
        cameras=sensors(model, rig, proto) if rig is not None else {})


def interface(task, robot, proto, space, arms, rig=None):
    """One serializable policy contract. Never include a fixture transform or a draw."""
    from . import resolve, robot_digest

    spec = resolve(robot)
    mounted = ("left", "right") if spec.dual else ("right",)
    sides = tuple(a.side for a in arms)
    if not sides or tuple(k for k in mounted if k in sides) != sides:
        raise ValueError("invalid active chain order")
    hand = ("both" if len(sides) == 2 else sides[0]) if spec.dual else "single"
    model = arms[0].m
    if proto.has_rgb and rig is None and model.ncam == len(spec.cameras):
        from .rig import onboard_for
        rig = onboard_for(model, robot)
    if proto.has_rgb and rig is None:
        from .rig import compile_model
        # Some fixtures simulate just the selected chain and render the parked
        # wrist on the full registered rig. Use its fixed camera calibration.
        camera_model, _, rig = compile_model(robot)
        cal = calibration(model, None, arms, proto)
        cal["cameras"] = sensors(camera_model, rig, proto)
    else:
        cal = calibration(model, rig, arms, proto)
    codes = dict(joint="rad/m", pose_base="m/xyzw/m", delta_base="m/rad/m", delta_tool="m/rad/m")
    cal.update(robot_sha256=robot_digest(robot), units=codes[proto.command],
               wrist="wrist" if hand == "single" else "both" if hand == "both" else hand+"_wrist")
    if set(cal["cameras"]) != set(proto.cameras):
        raise ValueError("configured camera absent from registered rig")
    payload = json.dumps(cal, sort_keys=True, allow_nan=False).encode()
    cal["calibration_sha256"] = hashlib.sha256(payload).hexdigest()
    return Interface(task, robot, proto.start, proto.hz, proto.horizon, proto.observation,
                     tuple(proto.cameras), proto.command, proto.maximum_chunk,
                     tuple(space.low.tolist()), tuple(space.high.tolist()), cal, hand,
                     task_id(task), mounted, sides, robot)
