"""Side-addressed joint control. All IK here runs in a scratch MjData."""
import numpy as np
import mujoco as mj
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from . import resolve


class ReachError(ValueError, ArithmeticError):
    pass


class Arm:
    def __init__(self, model, chain):
        self.m = model
        self.chain = chain
        self.side = chain.side
        self.work = mj.MjData(model)
        self.indices = np.array([model.joint(k).id for k in chain.joints], dtype=int)
        self.joints = self.indices[:-2]
        self.qpos = model.jnt_qposadr[self.indices]
        self.dofs = model.jnt_dofadr[self.indices]
        self.act = np.array([model.actuator("target/"+k).id for k in chain.joints], dtype=int)
        self.low, self.high = model.jnt_range[self.joints].T
        self.tcp = model.site(self.side+"_tcp").id
        self.link = model.site_bodyid[self.tcp]
        root = model.body_rootid[self.link]
        mj.mj_kinematics(model, self.work)
        self.base = self.work.xpos[root].copy()
        self.rotation = self.work.xmat[root].reshape(3, 3).copy()
        self.local = model.site_pos[self.tcp].copy()
        self.axes = Rotation.from_quat(np.roll(model.site_quat[self.tcp], -1)).as_matrix()
        self.jacp = np.zeros((3, model.nv))
        self.jacr = np.zeros_like(self.jacp)
        self.pads = tuple(model.body(k).id for k in chain.pads)

    def read(self, d):
        q = d.qpos[self.qpos]
        return np.r_[q[:-2], self.chain.measure(q[-2:])]

    def pose(self, d):
        return d.site_xpos[self.tcp].copy(), d.site_xmat[self.tcp].reshape(3, 3).copy()

    def drives(self, q, gap):
        return np.r_[np.clip(q, self.low, self.high), self.chain.fingers(gap)]

    def target(self, d, q, gap, reset=False):
        u = self.drives(q, gap)
        d.ctrl[self.act] = u
        if reset:
            d.qpos[self.qpos] = u

    def at(self, q):
        d, m = self.work, self.m
        d.qpos[self.qpos[:-2]] = q
        mj.mj_kinematics(m, d)
        R = d.xmat[self.link].reshape(3, 3)
        return d.xpos[self.link]+R @ self.local, R @ self.axes

    def forward(self, q):
        """Kinematics at the registered TCP in this chain's fixed base frame."""
        q = np.asarray(q, dtype=float)
        if q.shape != self.low.shape or not np.isfinite(q).all():
            raise ValueError("invalid joint vector")
        p, R = self.at(q)
        return self.rotation.T @ (p-self.base), self.rotation.T @ R

    def solve_base(self, p, R, previous, tolerance=5.e-5):
        return self.solve(self.base+self.rotation @ p, self.rotation @ R, previous, tolerance=tolerance)

    def error(self, q, p, Q):
        a, A = self.at(q)
        return np.r_[a-p, .14*Rotation.from_matrix(A @ Q.T).as_rotvec()]

    def jac(self, q, p, Q):
        a, _ = self.at(q)
        mj.mj_comPos(self.m, self.work)
        mj.mj_jac(self.m, self.work, self.jacp, self.jacr, a, self.link)
        return np.vstack((self.jacp, .14*self.jacr))[:, self.dofs[:-2]]

    def solve(self, p, Q, initial=None, restarts=0, tolerance=2e-6):
        """Return a nearby joint solution. Never teleport or silently snap a part."""
        q0 = np.asarray(self.chain.home if initial is None else initial)
        q = np.clip(q0.copy(), self.low, self.high)
        eye = 2.e-9*np.eye(6)
        for _ in range(40):
            err = self.error(q, p, Q)
            norm = np.linalg.norm(err)
            if norm < min(tolerance, 1e-8):
                return q
            J = self.jac(q, p, Q)
            delta = -J.T @ np.linalg.solve(J @ J.T + eye, err)
            q = np.clip(q + delta/max(1., np.max(np.abs(delta))/.15), self.low, self.high)
        if not restarts:
            if np.linalg.norm(self.error(q, p, Q)) < tolerance:
                return q
            raise ReachError(f"outside local workspace of {self.side} arm")
        rng = np.random.default_rng(997)
        best = np.inf
        for i in range(restarts):
            q = np.clip(q0, self.low, self.high) if i == 0 else rng.uniform(self.low, self.high)
            # Damped fit for redundant arms; trust region enforces joint limits.
            fit = least_squares(self.error, q, jac=self.jac, args=(p, Q),
                                bounds=(self.low, self.high), ftol=1e-12, gtol=1e-11,
                                xtol=1e-11, max_nfev=120)
            best = min(best, np.linalg.norm(fit.fun))
            if np.linalg.norm(fit.fun) < tolerance:
                return fit.x
        raise ReachError(f"{self.side} arm residual {best:.3g}")

    def command(self, d, x, mode):
        return self.decode(d.ctrl, x, mode)

    def decode(self, ctrl, x, mode):
        if mode == "joint":
            return x[:-1], x[-1]
        previous = ctrl[self.act[:-2]]
        p, R = self.forward(previous)
        if mode == "pose_base":
            if abs(np.linalg.norm(x[3:7])-1.) > 1.e-5:
                raise ValueError("expected a unit xyzw quaternion")
            p = x[:3]
            R = Rotation.from_quat(x[3:7]).as_matrix()
        elif mode in ("delta_base", "delta_tool"):
            A = Rotation.from_rotvec(x[3:6]).as_matrix()
            if mode == "delta_base":
                p, R = p+x[:3], A @ R
            else:
                p, R = p+R @ x[:3], R @ A
        else:
            raise ValueError("invalid control mode")
        q = self.solve_base(p, R, previous)
        return q, x[-1]


def forward(arms, q, side=None):
    if side is None and len(arms) == 1:
        return arms[0].forward(q)
    for arm in arms:
        if arm.side == side:
            return arm.forward(q)
    raise ValueError("select an active arm by side")


def validate_action(u, space, mode):
    if not space.contains(u) or not np.isfinite(u).all():
        raise ValueError("invalid action shape or bounds")
    if mode == "pose_base":
        norms = np.linalg.norm(u.reshape(-1, 8)[:, 3:7], axis=1)
        if np.any(np.abs(norms-1.) > 1.e-5):
            raise ValueError("expected a unit xyzw quaternion")


def commands(arms, ctrl, action, space, mode):
    """Validate all blocks before solving any of them. Never mutate live controls."""
    validate_action(action, space, mode)
    blocks = np.split(action, len(arms))
    return [a.decode(ctrl, x, mode) for a, x in zip(arms, blocks, strict=True)]


def plan(arms, ctrl, action, space, mode, steps):
    """Sample a validated robot command in the active chain order."""
    targets = commands(arms, ctrl, action, space, mode)
    previous = np.concatenate([ctrl[a.act] for a in arms])
    goal = np.concatenate([a.drives(*x) for a, x in zip(arms, targets, strict=True)])
    return interpolate(previous, goal, steps, arms[0].m.opt.timestep)


def standby(m, d, platform, arms, *, gap=.054, balcony=False):
    spec = resolve(platform)
    sides = ("left", "right") if spec.dual else ("right",)
    postures = dict(zip(sides, spec.standby, strict=True))
    for arm in arms:
        q = postures[arm.side]
        if balcony:
            q = np.array(q, dtype=float)
            if spec.options.get("lift_axis", 1) == 0:
                q[0] -= np.sign(q[0])*spec.lift
            else:
                q[1] -= spec.lift
        if np.any(q < arm.low) or np.any(q > arm.high):
            raise RuntimeError("invalid standby")
        opening = arm.chain.measure(d.ctrl[arm.act[-2:]]) if gap is None else gap
        arm.target(d, q, opening, reset=True)
    mj.mj_forward(m, d)


def interpolate(previous, goal, steps, dt):
    """Linear actuator setpoints at 500 Hz, with exact arrival on the policy tick."""
    stride = max(1, round(.002/dt))
    for start in range(0, steps, stride):
        n = min(stride, steps-start)
        yield (goal if start+n == steps else previous+(goal-previous)*((start+n)/steps)), n


def advance(m, d, arms, commands, steps, *, observe=None, physics=None, on_contact=None):
    """Integrate the scene at its physics rate without changing the command clock."""
    previous = d.ctrl.copy()
    goal = previous.copy()
    for a, (q, gap) in zip(arms, commands, strict=True):
        goal[a.act] = a.drives(q, gap)
    elapsed = 0
    for target, n in interpolate(previous, goal, steps, m.opt.timestep):
        d.ctrl[:] = target
        elapsed += n
        if on_contact is not None:
            # Thin compliant features can snap past one another between two
            # 500 Hz command samples. Inspect the actual contacts of each
            # integration step, without resampling any control targets.
            for _ in range(n):
                if physics is None:
                    mj.mj_step(m, d)
                else:
                    physics.step(m, d, 1)
                on_contact(m,d)
        elif physics is None:
            mj.mj_step(m, d, n)
        else:
            physics.step(m, d, n)
        if observe is not None and elapsed < steps:
            mj.mj_forward(m, d)
            observe(m, d, n*m.opt.timestep)
    # Keep the observation and its transform at the same instant as qpos.
    mj.mj_forward(m, d)
    if observe is not None:
        return observe(m, d, n*m.opt.timestep)
