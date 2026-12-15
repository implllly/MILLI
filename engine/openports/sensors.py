"""Mounted pinhole calibration and deterministic frustum checks. No camera follows the goal."""

from dataclasses import asdict, dataclass
import hashlib
import json

import mujoco as mj
import numpy as np

from ethernet import panda_sensor
from precisionbench.adapters import System


@dataclass(frozen=True)
class Camera:
    name: str
    parent: str
    reference: tuple
    K: tuple
    position_m: tuple
    quat_wxyz: tuple
    model: str

    def project(self, d, points):
        cam = d.camera(self.name)
        z = (np.atleast_2d(points) * 0.001 - cam.xpos) @ cam.xmat.reshape(3, 3) * [1.0, -1.0, -1.0]
        uv = z[:, :2] / np.maximum(z[:, 2:], 1.0e-8) * self.K[:2] + self.K[2:]
        return uv, z[:, 2]

    def shape(self, width):
        w, h = self.reference
        return round(width * h / w), width, 3

    def check(self, d, points):
        px, depth = self.project(d, points)
        size = np.array(self.reference)
        margin = np.minimum((px + 0.5) / size, (size - 0.5 - px) / size).min(1)
        margin[depth < 0.006] = -1.0
        return dict(
            px=px.round(4).tolist(),
            margin=float(margin.min()),
            fraction=float((margin >= 0.0).mean()),
            distance_mm=(1.0e3 * depth).round(3).tolist(),
        )


def built_in(v, name):
    m = v.m
    if name not in v.cameras:
        raise ValueError('only the mounted pair can be requested')
    i = m.camera(name).id
    parent = m.body(m.cam_bodyid[i]).name
    if m.cam_bodyid[i] <= 0 or m.cam_mode[i] != mj.mjtCamLight.mjCAMLIGHT_FIXED:
        raise ValueError('camera detached from its link')
    if name == 'wrist_cam':
        assert v.arm == 'l5' and tuple(m.cam_resolution[i]) == (1280, 720)
        size = (1280, 720)
        fx, fy = m.cam_intrinsic[i, :2] / m.cam_sensorsize[i] * m.cam_resolution[i]
        K = (float(fx), float(fy), 639.5, 359.5)
        model = 'menagerie-l5-native'
    elif name == 'hand_camera':
        assert v.arm == 'panda'
        panda_sensor.verify(m)
        size = panda_sensor.NATIVE
        K = panda_sensor.K
        model = panda_sensor.MOUNT
    else:
        assert name in ('head', 'robotwin_wrist')
        # Preserve the original pair's 4:3 projection and half-pixel convention.
        size = (640, 480)
        f = float(240.0 / np.tan(np.deg2rad(m.cam_fovy[i] * 0.5)))
        K = (f, f, 319.5, 239.5)
        model = 'base-post-usb-rj45' if name == 'head' else 'robotwin-piper'
    assert parent == (m.body(1).name if name == 'head' else v.r.spec.wrist)
    return Camera(name, parent, size, K, tuple(m.cam_pos[i]), tuple(m.cam_quat[i]), model)


def sight(v, d, camera, pts):
    """Count only arm visual surfaces occluding targets in the calibrated field of view."""
    result = camera.check(d, pts)
    hit = np.zeros(1, np.int32)
    groups = np.array([0, 0, 1, 0, 0, 0], np.uint8)
    eye = d.camera(camera.name).xpos
    body = v.m.body(camera.parent).id
    hits = []
    for p in pts:
        vec = p * 0.001 - eye
        dist = np.linalg.norm(vec)
        t = mj.mj_ray(v.m, d, eye, vec / dist, groups, 1, body, hit)
        hits.append(v.m.body(v.m.geom_bodyid[hit[0]]).name if 0.0 <= t < dist - 0.0001 else None)
    result['arm_in_front'] = hits
    return result


def contract(env, wrist):
    x, p = env.a, env.protocol
    m, n = x.m, x.n
    if wrist != x.cameras[1] or set(p.cameras) != set(x.cameras):
        raise ValueError('two mounted views required')
    names = tuple(m.joint(i).name for i in range(n + 2))
    extrinsic = [asdict(built_in(x, k)) for k in p.cameras]
    data = dict(
        arm=env.arm,
        joints=names,
        axes=m.jnt_axis[: n + 2].tolist(),
        limits=m.jnt_range[: n + 2].tolist(),
        rate=p.hz,
        interval=p.stride,
        cameras=extrinsic,
        width=p.width,
        command=p.command,
        tcp=list(x.r.spec.tcp),
        attitude=x.r.fixed.tolist(),
        sign=x.r.spec.sign,
        bias=x.r.spec.bias,
        base=m.body_pos[1].tolist(),
        motor=m.actuator_gainprm[:, 0].tolist(),
        ctrllimits=m.actuator_ctrlrange.tolist(),
        output=x.r.spec.fingers,
    )
    tag = hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()
    units = {
        'joint': 'rad/m',
        'pose_base': 'm/xyzw/m',
        'delta_tool': 'm/rad/m',
        'delta_base': 'm/rad/m',
    }[p.command]
    return System(env.arm, p.command, p.hz, names, wrist, tag, 'open-usb-v1', units, env.task)
