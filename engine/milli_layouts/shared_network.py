"""RJ45 station for directory-defined rigs. The archive retains its original solver setup."""
from dataclasses import asdict
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from engine.milli_robots import signals
from engine.milli_robots.motion import Arm, ReachError, standby
from engine.milli_robots.rig import LEFT, RIGHT, compile_model
from ethernet.cell import Cell, Setup, surroundings
from ethernet.cert import Scope
from ethernet.cord import tether
from ethernet.mechanics import (BLADE, CORD, FINGER, FIX, JACK, NEAR, PLUG, TAB,
                                Structure, body, node)
from ethernet.roll import Run
from precisionbench.ethernet import RJ45, TEXT
from precisionbench.evaluation import Interface
from .network import propose
from .sampling import Infeasible, pose


def populate(root, c):
    # Translate only the robot collision groups, before adding station geometry.
    # The industrial meter uses different category bits from the general rig.
    for geom in root.findall(".//worldbody//geom"):
        side = int(geom.get("contype", 0))
        if geom.get("group") == "3" and side in (LEFT, RIGHT):
            own, other = (1024, 2048) if side == LEFT else (2048, 1024)
            geom.set("contype", str(FINGER | own))
            geom.set("conaffinity", str(JACK | PLUG | BLADE | TAB | CORD | FIX | NEAR | other))
    scene = Structure(c.step_us, root=root, stiff=max(62.e-6, 2.48e-6*c.step_us))
    surroundings(scene, c)
    plug = body(scene.w, "plug", c.start()+[0., 0., .002], (0, 0, c.A))
    node(plug, "freejoint", name="plug_free")
    scene.plug(plug)
    tether(scene, c, plug)


class Plant:
    """Bind the existing per-substep contact witness to the controlled pad pair."""
    pose = Cell.pose

    def __init__(self, m, c, arm):
        self.m, self.c, self.d = m, c, mj.MjData(m)
        self.j = int(m.jnt_qposadr[m.joint("plug_free").id])
        self.il = int(m.jnt_qposadr[m.joint("latch").id])
        if self.il != self.j + 7:
            raise ValueError("RJ45 witness requires the latch after the plug")
        self.idp = m.body("plug").id
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        self.r = SimpleNamespace(
            n=arm.chain.n, wrist=m.body(arm.chain.wrist).id, d=arm.work,
            spec=SimpleNamespace(fingers=arm.chain.pads),
            gap=lambda d: arm.read(d)[-1]*1000,
            xyz=lambda d: arm.pose(d)[0]*1000)


class RegisteredNetwork(RJ45):
    """One active right arm. Other chains stay servoed at their declared standby."""
    def __init__(self, robot, task, c, settings):
        self.arm, self.c, self.task = robot.key, c, task.task
        self.protocol = p = task.protocol(settings, robot.cameras)
        m, chains, self.rig = compile_model(robot.key, lambda root: populate(root, c))
        self.arms = tuple(Arm(m, chain) for chain in chains)
        self.active = self.arms[-1]
        self.a = Plant(m, c, self.active)
        self.a.onboard = self.rig
        self.action_space = signals.bounds([self.active], p.command)
        self.f = self.folder = self.s = self.last = None
        self.ended = True
        self.cache = {}

    def reset_layout(self, seed, posture):
        if posture != "home":
            raise ValueError("the registered RJ45 rig supports home starts only")
        m, d = self.a.m, self.a.d
        mj.mj_resetData(m, d)
        standby(m, d, self.arm, self.arms)
        if d.ncon:
            raise Infeasible("home_contact")
        self.s = Run(self.a, False)
        self.s.meter = Scope(self.a)
        self.idx, self.clock0, self.exposures = 0, d.time, 0
        self.ended, self.fault, self.last = False, "", None
        self.journal, self.cache = [], {}
        obs = self._observe()
        self.observation_space = signals.observation_space(
            {k: v for k, v in obs.items() if k not in ("images", "exposure_s")}, self.protocol)
        return obs, {}

    def robot_interface(self):
        p, box = self.protocol, self.action_space
        cal = signals.calibration(self.a.m, self.rig, [self.active], p)
        return Interface(self.task, self.arm, p.start, p.hz, p.horizon, p.observation,
                         tuple(p.cameras), p.command, p.maximum_chunk,
                         tuple(box.low), tuple(box.high), cal, "single")

    def specification(self):
        return dict(task=self.task, protocol=asdict(self.protocol),
                    options=dict(arm=self.arm, backend="registered-rj45-v1"))

    def _observe(self):
        p, d = self.protocol, self.a.d
        obs = dict(instruction=TEXT[p.language], time_s=np.array([d.time-self.clock0]))
        if p.observation != "rgb":
            obs.update(signals.vector_obs([self.active], d))
        if p.observation == "state":
            obs.update(qpos=d.qpos.copy(), qvel=d.qvel.copy())
        if p.has_rgb:
            if not self.cache or self.idx % p.stride == 0:
                self.cache = {name: self._rgb(name) for name in p.cameras}
                self.stamp = obs["time_s"].copy()
            obs.update(images={k: v.copy() for k, v in self.cache.items()},
                       exposure_s=self.stamp.copy())
        return obs

    def _public_command(self, u):
        arm, d, m, p = self.active, self.a.d, self.a.m, self.protocol
        try:
            q, gap = arm.command(d, u, p.command)
        except ReachError:
            self.fault = "unreachable_pose"
            return
        before = d.ctrl.copy()
        arm.target(d, q, gap)
        delta = d.ctrl-before
        steps = round(1./(p.hz*m.opt.timestep))
        count = round(200./p.hz)
        for j in range(1, count+1):
            d.ctrl[:] = before + delta*(j/count)
            self.s.meter.advance(round(steps*j/count)-round(steps*(j-1)/count))
        mj.mj_forward(m, d)


def build(robot, task, draw, settings):
    installation = Setup(k=robot.key, step_us=25, cord=14, pad=1)
    c = propose(robot.key, draw, installation=installation)
    return (RegisteredNetwork(robot, task, c, settings),
            pose(c.start(), c.target(), c.angle, hand="single", backend="registered-rj45-v1"))
