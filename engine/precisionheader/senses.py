"""Camera calibration and actuator registration for the header fixture."""

from dataclasses import asdict, replace
from .post import CARRIER
import hashlib
import json
import numpy as np
import mujoco as mj
from usbbay.bimanual import cams
from openports.sensors import Camera, built_in
from precisionbench.adapters import System
from precisionbench.servo import Servo as Dual
from precisionbench.fixtures import ICSP


def camera(station, name):
    if name not in station.cameras:
        raise ValueError('unknown camera link')
    if not station.dbl:
        ref = built_in(station, name)
        return replace(ref, model=CARRIER) if name == 'head' else ref
    model = station.m
    source = cams[name]
    cam = model.camera(name)
    assert cam.mode.item() == mj.mjtCamLight.mjCAMLIGHT_FIXED
    parent = model.body(cam.bodyid.item()).name
    assert parent == source['parent'] and cam.bodyid.item() > 0
    np.testing.assert_allclose(cam.pos, source['xyz'], atol=1e-8, rtol=0.0)
    return Camera(
        name,
        parent,
        (640, 480),
        tuple(source['K']),
        tuple(cam.pos),
        tuple(cam.quat),
        'ac-one-calibration',
    )


class PairServo(Dual):
    """Use the mounted pad centre, z towards the part, x along the plate across the jaw."""

    def __init__(self, station, protocol):
        super().__init__(station, protocol)
        self.axes = station.C.T @ np.diag([1.0, -1.0, -1.0])

    def forward(self, q):
        d = self.k
        d.qpos[self.arm] = q
        mj.mj_kinematics(self.model, d)
        r = d.xmat[self.mount].reshape(3, 3)
        return d.xpos[self.mount] + r @ self.local - self.base, r @ self.axes


def contract(env, wrist):
    p = env.protocol
    v = env.a
    from robot_views import wrist_for
    if set(p.cameras) - set(v.cameras) or wrist != wrist_for(env):
        raise ValueError('invalid camera or actuator chain')
    m = v.m
    joints = tuple(m.joint(i).name for i in range(v.a, v.a + v.n + 2))
    physical = slice(v.a, v.a + v.n + 2)
    blob = {
        'arm': env.arm,
        'joints': joints,
        'camera': [asdict(camera(v, k)) for k in p.cameras],
        'axes': m.jnt_axis[physical].tolist(),
        'limits': m.jnt_range[physical].tolist(),
        'motor': m.actuator_gainprm[v.active, 0].tolist(),
        'ctrl': m.actuator_ctrlrange[v.active].tolist(),
        'command': p.command,
        'rate': p.hz,
        'stride': p.stride,
        'width': p.width,
        'blade_center_m': v.local_point.tolist(),
        'tcp_axes': env.servo.axes.tolist(),
        'jaw_sign': 1 if v.dbl else v.r.spec.sign,
        'bias': 0.0 if v.dbl else v.r.spec.bias,
        'mount': v.wrist,
        'base_m': env.servo.base.tolist(),
        'pad_dimensions': m.geom_size[v.pads].tolist(),
        'tip_positions': m.body_pos[v.tool_ids].tolist(),
        'tip_quats': m.body_quat[v.tool_ids].tolist(),
    }
    h = hashlib.sha256(json.dumps(blob, allow_nan=False, sort_keys=True).encode()).hexdigest()
    units = dict(delta_base='m/rad/m', delta_tool='m/rad/m', pose_base='m/xyzw/m', joint='rad/m')
    return System(env.arm, p.command, p.hz, joints, wrist, h, 'narrow-header-1', units[p.command], ICSP)
