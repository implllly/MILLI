"""Side-addressed joint control. All IK here runs in a scratch MjData."""
import numpy as np
import mujoco as mj
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .roster import DT, yaw


class ReachError(ValueError):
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
        self.jacp = np.zeros((3, model.nv))
        self.jacr = np.zeros_like(self.jacp)
        self.pads = tuple(model.body(k).id for k in chain.pads)

    def read(self, d):
        q = d.qpos[self.qpos]
        return np.r_[q[:-2], self.chain.measure(q[-2:])]

    def pose(self, d):
        return d.site_xpos[self.tcp].copy(), d.site_xmat[self.tcp].reshape(3, 3).copy()

    def target(self, d, q, gap, reset=False):
        u = np.r_[np.clip(q, self.low, self.high), self.chain.fingers(gap)]
        d.ctrl[self.act] = u
        if reset:
            d.qpos[self.qpos] = u

    def at(self, q):
        d, m = self.work, self.m
        d.qpos[self.qpos[:-2]] = q
        mj.mj_kinematics(m, d)
        R = d.xmat[self.link].reshape(3, 3)
        p = d.xpos[self.link]+R @ m.site_pos[self.tcp]
        Q = R @ Rotation.from_quat(np.roll(m.site_quat[self.tcp], -1)).as_matrix()
        return p, Q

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
        for _ in range(14):
            err = self.error(q, p, Q)
            norm = np.linalg.norm(err)
            if norm < min(tolerance, 1e-8):
                return q
            J = self.jac(q, p, Q)
            delta = -J.T @ np.linalg.solve(J @ J.T + eye, err)
            q = np.clip(q + delta/max(1., np.max(np.abs(delta))/.29), self.low, self.high)
        if not restarts:
            if np.linalg.norm(self.error(q, p, Q)) < tolerance:
                return q
            raise ReachError(f"outside local workspace of {self.side} arm")
        rng = np.random.default_rng(997)
        best = np.inf
        for i in range(restarts):
            q = q0 if i == 0 else rng.uniform(self.low, self.high)
            # Damped fit for redundant arms; trust region enforces joint limits.
            fit = least_squares(self.error, q, jac=self.jac, args=(p, Q),
                                bounds=(self.low, self.high), ftol=1e-12, gtol=1e-11,
                                xtol=1e-11, max_nfev=120)
            best = min(best, np.linalg.norm(fit.fun))
            if np.linalg.norm(fit.fun) < tolerance:
                return fit.x
        raise ReachError(f"{self.side} arm residual {best:.3g}")

    def command(self, d, x, mode):
        if mode == "joint":
            return x[:-1], x[-1]
        previous = d.ctrl[self.act[:-2]]
        p, R = self.at(previous)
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
        q = self.solve(p, R, previous, tolerance=5.e-5)
        return q, x[-1]


# Independent of the episode layout. Left before right even where the CAD was
# authored in right-to-left order. Stored seeds avoid platform-specific IK branches.
STANDBY = {
    "ac": ((-.13045, 1.64421, 1.45883, -1.38541, 0., -.13045),
           (.11824, 1.64252, 1.45701, -1.38528, 0., .11824)),
    "piper": ((-.29077, 1.71896, -1.25704, 0., 1.19612, -.29078),),
    "dual_piper": ((.33384, 1.65398, -1.17554, 0., 1.1796, -.05617),
                   (-.34351, 1.65398, -1.17554, 0., 1.1796, .04648)),
    "l5": ((-.24131, 1.62684, 1.61699, -1.56095, 0., -.24131),),
    "panda": ((-.2235, -.19239, .01916, -2.73851, .00653, 2.54615, .57530),),
    "tianji": ((2.19993, .54077, -2.33122, -2.1224, -.25119, -.68973, -1.34281),
               (-1.91218, .82944, 1.94522, -2.12239, .18601, -.75869, .93428)),
}


# Raise the arms clear of the 3-D canopy before gravity settling. This is a
# constant shoulder offset across every balcony layout, independent of targets.
BALCONY_LIFT = {"ac": .68, "piper": .86, "dual_piper": .86, "l5": .68,
                "panda": .58, "tianji": .42}


def standby(m, d, platform, arms, *, balcony=False):
    for arm, q in zip(arms, STANDBY[platform], strict=True):
        if balcony:
            q = np.array(q)
            if platform == "tianji":
                q[0] -= np.sign(q[0])*BALCONY_LIFT[platform]
            else:
                q[1] -= BALCONY_LIFT[platform]
        if np.any(q < arm.low) or np.any(q > arm.high):
            raise RuntimeError("invalid standby")
        arm.target(d, q, .054, reset=True)
    mj.mj_forward(m, d)


def advance(m, d, arms, commands, steps, *, observe=None, physics=None, on_contact=None):
    """Piecewise linear position targets at 500 Hz, contact integration at 2 kHz."""
    previous = d.ctrl.copy()
    for a, (q, gap) in zip(arms, commands, strict=True):
        a.target(d, q, gap)
    goal = d.ctrl.copy()
    for start in range(0, steps, 4):
        n = min(4, steps-start)
        d.ctrl[:] = previous+(goal-previous)*((start+n)/steps)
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
        if observe is not None and start+n < steps:
            mj.mj_forward(m, d)
            observe(m, d, n*m.opt.timestep)
    # Keep the observation and its transform at the same instant as qpos.
    mj.mj_forward(m, d)
    if observe is not None:
        return observe(m, d, n*m.opt.timestep)
