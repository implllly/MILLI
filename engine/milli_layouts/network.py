"""Single-arm Ethernet deployment. The arm never receives preflight commands."""
from dataclasses import asdict, replace
import gymnasium as gym
import mujoco as mj
import numpy as np

from ethernet.cell import Cell
from ethernet.roll import setup, Run, rot
from ethernet.cert import Scope
from ethernet.mechanics import FIX, NEAR, JACK, FINGER, PLUG
from ethernet.cord import segments
from openports.reach import body_seed, trace
from precisionbench.ethernet import RJ45
from workpose.corridor import corridor
from workpose.design import Network

from .connectors import head_frame, in_frame
from .sampling import Infeasible, pose


def propose(arm, draw, *, installation=None):
    r = draw.rng()
    # The mast is fixed. Place a continuous two-point arrangement around
    # the central work area, keeping the two supporting bases independent.
    angle = r.choice((-1, 1)) * r.uniform(23, 96)
    if installation is None:
        installation = setup(arm, step_us=25, cord=14, pad=1)
    c = replace(installation, angle=angle,
                length=r.uniform(121, 157), lateral=r.uniform(-8, 29))
    midpoint = np.array([r.uniform(320, 417), r.uniform(-64, 66)])
    port = midpoint + (c.center() - c.start())[:2] / 2
    c = replace(c, cx=float(port[0]), cy=float(port[1]))
    points = segments(c.z0, c.cord, c.reach) @ c.H.T + c.start()
    if np.min(np.minimum(points[:, :2] - [-91, -673], [888, 707] - points[:, :2])) < 0:
        raise Infeasible("cord_border")
    return c


def clear(cell, path, joints):
    """Scratch FK at the approach, grasp, lift, transfer, entry and departure.
    The original plug stays in its nest here. Test the arm against stationary
    hardware throughout and check for pad opposition at the actual pickup.
    """
    m, r = cell.m, cell.r
    d = mj.MjData(m)
    fingers = set(m.body(name).id for name in r.spec.fingers)
    for i in sorted(set(range(0, len(joints), 3)).union(path.keys)):
        d.qpos[:r.n+2] = r.joints(joints[i], path.gaps[i])
        mj.mj_fwdPosition(m, d)
        if i == 0 and d.ncon:
            return False
        touch = set()
        for x, y in d.contact.geom:
            if m.geom_contype[y] & FINGER:
                x, y = y, x
            if not (m.geom_contype[x] & FINGER):
                continue
            mask = m.geom_contype[y]
            if mask & (FIX | NEAR | JACK | FINGER):
                return False
            if i == path.keys[2] and mask & PLUG:
                touch.add(m.geom_bodyid[x])
        if i == path.keys[2] and not fingers.issubset(touch):
            return False
    return True


def approach(cell):
    """Compare approaches at a fixed installation, never sample by final success."""
    c, r = cell.c, cell.r
    path = corridor(Network(**asdict(c)), spacing=4.0)
    pick = path.points[path.keys[2]]
    feasible = []
    for flip in (c.flip, not c.flip):
        for pitch in (c.beta, 13.0, 0.0):
            r.att = c.H @ rot(-pitch) @ rot(yaw=180*int(flip)) @ r.fixed
            try:
                start = body_seed(r, pick, r.home)
                q, stats = trace(r, path, start)
            except ValueError:
                continue
            if stats["min_deg"] < 0.35 or not clear(cell, path, q):
                continue
            cost = np.linalg.norm(start-r.home) + stats["travel_deg"]/240.0
            cost += 0.5 * max(0.0, 1.0 - stats["min_deg"]/8.0)
            feasible.append((float(cost), pitch, flip, q[0].copy()))
    if not feasible:
        raise Infeasible("no_clear_grasp")
    _, pitch, flip, q = min(feasible, key=lambda x: x[0])
    cell.c = replace(c, flip=flip, beta=pitch)
    r.att = c.H @ rot(-pitch) @ rot(yaw=180*int(flip)) @ r.fixed
    return q


class SingleNetwork(RJ45):
    """Reuse v1.2 observations, servo, integrator, sensors and strict verdict."""
    def __init__(self, task, settings, cell, ready):
        super().__init__(task.protocol(settings), arm=task.arm)
        self.a, self.c, self.ready = cell, cell.c, ready

    def reset(self, *, seed=None, options=None):
        gym.Env.reset(self, seed=seed)
        if options:
            raise ValueError("per-episode overrides disabled")
        self.seed_id = int(seed)
        s = self.s = Run(self.a, False)
        s.meter = Scope(self.a)
        s.q = self.a.reset(height=24.0, gap=26.0, q0=self.ready.copy())
        xyz, wrist = self._world(s.q)
        self._align_log(xyz, wrist, 26.0)
        s.observe("reset")
        self.base = s.m.body_pos[1].copy()
        self.clock0, self.ended, self.last = s.d.time, False, None
        self.fault, self.idx, self.cache = "", 0, {}
        self.journal, self.exposures = [], 0
        return self._observe(), {}


def network(task, draw, settings):
    c = propose(task.arm, draw)
    cell = Cell(c)
    in_frame(1, c.start(), c.target(), c.H, camera=head_frame(cell))
    ready = approach(cell)
    env = SingleNetwork(task, settings, cell, ready)
    c = cell.c
    return env, pose(c.start(), c.target(), c.angle, hand="single", flipped=c.flip,
                     pitch_deg=c.beta)
