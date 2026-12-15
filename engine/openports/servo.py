"""SI public commands. Only feedback used by this servo is the robot state, never the workpiece."""

import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

from precisionbench.ethernet import bound, aspose


class Servo:
    def __init__(self, v, protocol):
        self.r = r = v.r
        self.k = r.d
        self.p = p = protocol
        self.m = m = v.m
        self.n = n = r.n
        self.jaw = slice(n, n + 2)
        self.base = m.body_pos[1].copy()
        assert np.allclose(m.body_quat[1], [1.0, 0.0, 0.0, 0.0])
        self.axes = r.fixed.T @ np.diag([1.0, -1.0, -1.0])
        self.scale = 0.04 / 255 if v.arm == 'panda' else 1.0
        self.upper = 2.0 * m.actuator_ctrlrange[-1, 1] * self.scale + r.spec.bias
        self.low = np.maximum(r.low, m.actuator_ctrlrange[:n, 0])
        self.high = np.minimum(r.high, m.actuator_ctrlrange[:n, 1])
        if p.command == 'joint':
            lo = np.r_[self.low, 0.0]
            hi = np.r_[self.high, self.upper]
        elif p.command == 'pose_base':
            lo = np.r_[[-1.4] * 3, [-1.0] * 4, 0.0]
            hi = np.r_[[1.4] * 3, [1.0] * 4, self.upper]
        elif p.command in ('delta_base', 'delta_tool'):
            lo = np.r_[[-0.015] * 3, [-0.14] * 3, 0.0]
            hi = np.r_[[0.015] * 3, [0.14] * 3, self.upper]
        else:
            raise ValueError('no private command frame')
        self.action_space = bound(lo, hi)
        self.period = round(1.0 / (p.hz * m.opt.timestep))
        if abs(self.period * m.opt.timestep * p.hz - 1.0) > 1.0e-9:
            raise ValueError('command clock is not on the simulation grid')
        self.slices = max(1, round(200.0 / p.hz))

    def forward(self, q):
        self.k.qpos[: self.n] = q
        mj.mj_kinematics(self.m, self.k)
        wrist = self.k.xmat[self.r.wrist].reshape(3, 3)
        return self.r.xyz(self.k) * 0.001 - self.base, wrist @ self.axes

    def aperture(self, ctrl):
        return float(2.0 * ctrl[-1] * self.scale + self.r.spec.bias)

    def plan(self, ctrl, u):
        if not self.action_space.contains(u) or not np.all(np.isfinite(u)):
            raise ValueError('command bounds')
        q0 = ctrl[: self.n].copy()
        g0 = self.aperture(ctrl)
        kind = self.p.command
        if kind != 'joint':
            x, T = self.forward(q0)
            if kind == 'pose_base':
                if abs(np.linalg.norm(u[3:7]) - 1.0) > 1.0e-5:
                    raise ValueError('unit quaternion xyzw required')
                delta = u[:3] - x
                omega = Rotation.from_matrix(Rotation.from_quat(u[3:7]).as_matrix() @ T.T).as_rotvec()
            else:
                axes = T if kind == 'delta_tool' else np.eye(3)
                delta = axes @ u[:3]
                omega = axes @ u[3:6]
        commands = []
        q = q0
        for i in range(1, self.slices + 1):
            f = i / self.slices
            if kind == 'joint':
                q = q0 + f * (u[:-1] - q0) if i < self.slices else u[:-1]
            else:
                self.r.att = Rotation.from_rotvec(f * omega).as_matrix() @ T @ self.axes.T
                try:
                    q = self.r.solve(x + f * delta + self.base, q)
                except ValueError as error:
                    raise ArithmeticError('unreachable pose') from error
            gap = u[-1] if i == self.slices else g0 + f * (u[-1] - g0)
            t = (gap - self.r.spec.bias) * 0.5 / self.scale
            z = np.r_[q, t]
            if (z < self.m.actuator_ctrlrange[:, 0] - 1.0e-10).any() or (
                z > self.m.actuator_ctrlrange[:, 1] + 1.0e-10
            ).any():
                raise ArithmeticError('drive outside range')
            commands.append((z, round(self.period * f) - round(self.period * (i - 1) / self.slices)))
        return commands

    def sense(self, d):
        q = d.qpos[: self.n]
        return dict(
            q=q,
            dq=d.qvel[: self.n],
            tcp=aspose(*self.forward(q)),
            gripper=np.array([self.r.gap(d) * 0.001]),
            target_q=d.ctrl[: self.n],
            target_gripper=np.array([self.aperture(d.ctrl)]),
        )
