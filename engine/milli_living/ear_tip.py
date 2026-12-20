"""Fit the soft sleeve onto a loose, oval-nozzle OpenEarable earpiece."""

import math

import numpy as np
from scipy.spatial.transform import Rotation

from .finger_contact import finger_bodies
from .ear_section import AXES, CENTER, LENGTH, ORIGIN
from .parts import relative
from .roster import yaw


class EarTip:
    category = "ear_tip"
    seconds = 48.0
    instruction = (
        "拿起硅胶耳套，对准耳机的椭圆出音嘴，压过凸缘并松手。",
        "Fit the silicone tip over the oval earbud nozzle and release it.",
    )

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        self.bud = np.r_[rng.uniform([335.0, -145.0], [486.0, 154.0]), 0.015]
        self.heading = rng.uniform(-math.pi, math.pi)
        for _ in range(128):
            delta = rng.uniform(-math.pi, math.pi)
            xy = self.bud[:2] + rng.uniform(45.0, 155.0) * np.array(
                [math.cos(delta), math.sin(delta)]
            )
            if 327.0 < xy[0] < 514.0 and abs(xy[1]) < 190.0:
                break
        else:
            raise ValueError("could not place the loose eartip")
        az = rng.uniform(-math.pi, math.pi)
        orientation = rng.choice([0.0, math.pi / 2, math.pi])
        self.R = yaw(az) @ Rotation.from_euler("x", orientation).as_matrix()
        self.start = np.r_[
            xy, np.choose(int(round(orientation * 2 / math.pi)), [0.022, 4.79, LENGTH + 0.022])
        ]
        self.layout = dict(
            version="openearable-201-v1",
            earbud_mm=self.bud.tolist(),
            yaw_rad=self.heading,
            tip_mm=self.start.tolist(),
            rotation=self.R.tolist(),
        )
        self.picked = False
        self.entered = False
        self.contact = np.zeros(2, bool)
        self.peak = np.zeros(2)
        self.stable = 0.0

    def assemble(self, root):
        from .components import assemble_parts
        assemble_parts(root, "ear_tip", {
            "earpiece": (self.bud, self.heading),
            "sleeve": (self.start, self.R),
        })

    def bind(self, m, d, arms):
        self.finger_bodies = finger_bodies(m, arms)
        self.tip = m.body("sleeve").id
        self.stem = m.body("earpiece").id
        self.tabs = [m.body(f"skirt/{i}").id for i in (-1, 1)]
        self.travel = [m.joint(f"skirt/travel{i}").qposadr[0] for i in (-1, 1)]
        self.pads = [set(a.pads) for a in arms]
        self.tcp = [a.tcp for a in arms]
        self.lip = m.geom("earpiece/lip").id
        self.floor = m.geom("desk/top").id
        self.vel = [m.jnt_dofadr[m.body_jntadr[i]] for i in [self.tip, self.stem]]

    def on_contact(self, m, d):
        touched = set()
        resting = False
        gap = d.qpos[self.travel] * 1000.0
        hit = np.zeros(2, bool)
        for (a, b), pair in zip(m.geom_bodyid[d.contact.geom], d.contact.geom):
            if self.tip in (a, b):
                touched.add(b if a == self.tip else a)
                resting |= self.floor in pair
            if self.lip in pair and self.stem in (a, b):
                t = b if a == self.stem else a
                if t in self.tabs:
                    hit[self.tabs.index(t)] = True
        grip = any(hand <= touched for hand in self.pads)
        pressed = not self.finger_bodies.isdisjoint(touched)
        self.picked |= bool(grip and not resting and d.xpos[self.tip, 2] > 0.007)
        # Direct contact with each lip witnesses the crossing even if the
        # preceding approach was between two actuator observations.
        self.contact |= hit & (gap > 0.11)
        self.peak = np.maximum(self.peak, gap * hit)
        return pressed, resting, gap

    def measure(self, m, d, elapsed):
        held, resting, gap = self.on_contact(m, d)
        p, R = relative(d, "earpiece", "sleeve")
        p = AXES.T @ (p - (ORIGIN - CENTER))
        R = AXES.T @ R
        depth = float(-p[2])
        tilt = math.degrees(math.acos(np.clip(R[2, 2], -1.0, 1.0)))
        twist = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        twist = abs((twist + 90.0) % 180.0 - 90.0)
        offset = float(np.linalg.norm(p[:2]))
        self.entered |= bool(
            self.picked and -0.65 < depth < 1.34 and tilt < 19.0 and offset < 1.13 and twist < 32.0
        )
        if depth < -1.8:
            self.entered = False
            self.contact[:] = False
            self.peak[:] = 0.0
        seated = bool(
            3.43 < depth < 4.24
            and tilt < 8.0
            and offset < 0.56
            and twist < 15.0
            and max(abs(gap)) < 0.114
        )
        stopped = all(
            np.linalg.norm(d.qvel[i : i + 3]) < 0.009
            and np.linalg.norm(d.qvel[i + 3 : i + 6]) < 0.8
            for i in self.vel
        )
        clear = not held and all(
            np.linalg.norm(d.site_xpos[site] - d.xpos[self.tip]) > 0.024 for site in self.tcp
        )
        ok = seated and self.contact.all() and stopped and clear and not resting
        self.stable = self.stable + elapsed if ok else 0.0
        return dict(
            success=bool(self.stable >= 0.20),
            stable_s=self.stable,
            picked=self.picked,
            entered=self.entered,
            spread_mm=gap.tolist(),
            crossed=self.contact.tolist(),
            tilt_deg=tilt,
            twist_deg=twist,
            offset_mm=offset,
            depth_mm=depth,
            peak_spread_mm=self.peak.tolist(),
            released=not held,
            withdrawn=clear,
            seated=seated,
        )
