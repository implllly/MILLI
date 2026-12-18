"""Bind a station meter to the registered robot controller."""
import numpy as np
from engine.milli_robots.motion import Arm, plan
from engine.milli_robots.signals import bounds, vector_obs


# The mechanical fixture drawings use +Z into the workpiece.
TCP_AXES=np.array([[0.,0.,-1.],[0.,-1.,0.],[-1.,0.,0.]]).T@np.diag([1.,-1.,-1.])
def pack(q,gap):return np.r_[q,.5*gap,.5*gap]
def public(u):
    if u.shape!=(8,)or u[6]!=u[7]:raise ValueError('asymmetric inputs')
    return np.r_[u[:6],u[6]+u[7]]


def active_arms(env):
    servos = env.servos if hasattr(env, "servos") else (env.servo,)
    return tuple(s.controller for s in servos)


def paired_plan(env, action):
    return plan(active_arms(env), env.a.d.ctrl, action, env.action_space,
                env.protocol.command, env.period)


class Servo:
    """Map the selected station block to the same Arm used by Everyday."""

    def __init__(self, station, protocol, *, platform=None, offset=None):
        from engine.milli_robots.rig import chains_for
        self.model = m = station.m
        self.p = protocol
        self.off = j = getattr(station, "a", 0) if offset is None else offset
        key = platform or getattr(station, "arm", "ac")
        chain = next(c for c in chains_for(m, key) if c.joints[0] == m.joint(j).name)
        self.controller = a = Arm(m, chain)
        self.n = n = chain.n
        self.arm = slice(j, j+n)
        self.jaw = slice(j+n, j+n+2)
        self.full = slice(j, j+n+2)
        if not np.array_equal(a.act, np.arange(j, j+n+2)):
            raise ValueError("station control block differs from the mounted arm")
        self.k, self.low, self.high = a.work, a.low, a.high
        self.base, self.local, self.axes = a.base, a.local, a.axes
        self.action_space = bounds((a,), protocol.command)
        self.period = round(1./(protocol.hz*m.opt.timestep))
        if abs(self.period*m.opt.timestep*protocol.hz-1.) > 1.e-9:
            raise ValueError("command clock is not on the integration grid")

    def forward(self, q):
        return self.controller.forward(q)

    def solve_fixture(self, xyz, orientation, q):
        """Convert the engineering drawing axes only for fixture preflight."""
        rotation = orientation @ TCP_AXES.T @ self.axes
        return self.controller.solve_base(xyz, rotation, q, tolerance=1.e-9)

    def plan(self, ctrl, u):
        return plan((self.controller,), ctrl, u, self.action_space, self.p.command, self.period)

    def sense(self, d):
        return vector_obs((self.controller,), d)
