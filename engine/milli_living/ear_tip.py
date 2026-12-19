"""Fit the soft sleeve onto a loose, oval-nozzle OpenEarable earpiece."""

import math
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from .finger_contact import finger_bodies
from .ear_section import AXES, CENTER, LENGTH, ORIGIN
from .parts import add, body, box, cylinder, inertia, relative, table
from .roster import DETAIL, FIXED, HANDS, PART, quat, yaw


def _contact(role):
    return dict(
        category=role,
        mask=HANDS | FIXED | (PART if role == DETAIL else DETAIL),
        mu=0.32,
        ref=0.001,
        condim=4,
        spin=0.00009,
        roll=0.000004,
    )


@lru_cache(maxsize=1)
def sections():
    """Convex exterior contact patches cut from the actual tessellation."""
    with np.load(
        Path(__file__).with_name("ear_assets") / "housing.npz", allow_pickle=False
    ) as data:
        v = np.vstack((data["front"], data["back"])).astype(float)
    x, y, z = ((v - ORIGIN) @ AXES).T
    result = {}
    for name, mask in (
        ("back", v[:, 2] <= 3.46),
        ("shell", (v[:, 2] > 2.7) & (v[:, 1] > 14.0) & (z <= -4.16)),
        ("neck", (z >= -4.13) & (z <= -1.50) & (np.abs(y) < 2.55) & (np.abs(x) < 3.39)),
        ("lip", (z >= -1.52) & (abs(y) < 2.42) & (abs(x) < 3.8)),
    ):
        points = np.unique((v[mask] - CENTER).round(4), axis=0)
        # Sample support points around the rounded lip. Raw CAD tessellates
        # the edge fillet extremely densely, at negligible contact benefit.
        if name in {"lip", "neck"}:
            t = np.arange(52) * (2 * np.pi / 52)
            rays = np.column_stack((np.cos(t), np.sin(t)))
            local = (points + CENTER - ORIGIN) @ AXES
            keep = []
            for sign in (-1.0, 1.0):
                for slope in (0.012, 0.52, 3.6):
                    keep.extend(
                        (local[:, :2] @ rays.T + local[:, 2, None] * sign * slope).argmax(0)
                    )
            points = points[np.unique(keep)]
        else:
            points = np.unique(points.round(2), axis=0)
        result[name] = points[ConvexHull(points).vertices]
    return result


def _mesh(root, parent, label, points, role):
    asset = root.find("asset")
    if asset is None:
        asset = add(root, "asset")
    add(asset, "mesh", name=label, vertex=points.ravel() * 0.001)
    options = _contact(role)
    add(
        parent,
        "geom",
        type="mesh",
        name=label,
        mesh=label,
        group=3,
        mass=0,
        contype=role,
        conaffinity=options["mask"],
        friction=(0.265, 0.00008, 0.000003),
        solref=(0.001, 1.0),
        solimp=(0.982, 0.999, 0.00005),
        condim=4,
    )


def _sleeve(root, w, scene):
    cap = body(w, "sleeve", scene.start, free=True)
    cap.set("quat", quat(scene.R))
    inertia(cap, 0.00038, (0.0, 0.0, 3.97), (3.65, 3.65, 4.08))
    # The skirt remains hollow. The two inner lips move independently.
    for j in range(24):
        a = 2.0 * math.pi * j / 24
        p = yaw(a) @ np.array([4.40, 0.0, 2.48])
        box(cap, f"sleeve/wall{j}", p, (0.59, 1.23, 4.96), a=a, **_contact(PART))
    for s in (-1, 1):
        box(cap, f"sleeve/flank{s}", (0.0, s * 3.19, 1.93), (4.26, 1.51, 3.84), **_contact(PART))
        tab = body(cap, f"skirt/{s}", (0.0, 0.0, 0.0))
        add(
            tab,
            "joint",
            name=f"skirt/travel{s}",
            type="slide",
            axis=(s, 0, 0),
            range=(-0.000045, 0.00075),
            stiffness=196.0,
            damping=0.15,
            armature=0.000092,
            solreflimit=(0.001, 1.0),
            solimplimit=(0.988, 0.999, 0.00005),
        )
        inertia(tab, 0.000014, (s * 3.64, 0.0, 1.15), (0.82, 0.57, 0.73))
        shape = [(3.96, 0.02), (3.99, 1.98), (3.365, 1.98), (3.365, 0.66), (3.83, 0.02)]
        points = np.array([(s * x, y, z) for y in (-1.08, 1.08) for x, z in shape])
        _mesh(root, tab, f"skirt/ridge{s}", points, PART)
    # Top collision rim spans the outlet. Sound transmission is not scored.
    cylinder(cap, "sleeve/end", (0.0, 0.0, 4.94), 4.47, 1.63, **_contact(PART))
    cylinder(cap, "sleeve/round", (0.0, 0.0, 6.24), 4.03, 1.48, **_contact(PART))
    cylinder(cap, "sleeve/crown", (0.0, 0.0, 7.42), 3.18, 1.60, **_contact(PART))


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
        w = root.find("worldbody")
        table(w)
        bud = body(w, "earpiece", self.bud, self.heading, free=True)
        inertia(bud, 0.0088, (0.0, 3.62, 6.4), (10.4, 6.42, 10.64))
        for key, v in sections().items():
            _mesh(root, bud, "earpiece/" + key, v, DETAIL)
        _sleeve(root, w, self)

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
