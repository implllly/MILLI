"""Policy-visible channels shared by registered workcells."""
import numpy as np
from gymnasium import spaces
from scipy.spatial.transform import Rotation


def bounds(arms, mode):
    pairs = []
    for a in arms:
        if mode == "joint":
            lo, hi = a.low, a.high
        elif mode == "pose_base":
            hi = np.array([1.4]*3+[1.]*4)
            lo = -hi
        else:
            hi = np.array([.015]*3+[.14]*3)
            lo = -hi
        pairs.append((np.r_[lo, 0.], np.r_[hi, a.chain.gap_max]))
    lo, hi = (np.concatenate(v) for v in zip(*pairs))
    return spaces.Box(lo, hi, dtype=np.float64)


def sensors(model, rig, protocol):
    if not protocol.has_rgb:
        return {}
    scale = protocol.width/640
    details = {}
    for name, view in rig.cameras.items():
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
        p, R = a.pose(d)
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


def calibration(model, rig, arms, proto):
    return dict(
        frame="world, x forward, y left, z up, metres, radians, quaternion xyzw",
        sides=[a.side for a in arms],
        joints=[a.chain.joints[:-2] for a in arms],
        tcp=[model.site(a.tcp).name for a in arms],
        gap_m=[a.chain.gap_max for a in arms],
        cameras=sensors(model, rig, proto))
