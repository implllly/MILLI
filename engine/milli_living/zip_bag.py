"""Sequential compression of an empty, single-track sandwich bag."""

import numpy as np

from .finger_contact import finger_bodies
from .parts import add, body, box, inertia, table
from .roster import DETAIL, FIXED, HANDS, PART
from .zip_section import (
    CLOSED,
    COUNT,
    HALF,
    LENGTH,
    MOUTH,
    PITCH,
    SOCKET,
    SPAN,
    WEB,
    WIDTH,
    X,
    clasp,
    rib,
)


def _profiles(root):
    assets = root.find("asset")
    if assets is None:
        assets = add(root, "asset")
    for name, width, section in [("rib", SPAN, rib), ("hook", PITCH - 0.02, clasp)]:
        for side in (-1, 1):
            pts = np.array([(x, y, z) for x in (-width / 2, width / 2) for y, z in section(side)])
            add(assets, "mesh", name=f"zip/{name}{side}", vertex=pts.ravel() * 0.001)


def _profile(part, kind, side, suffix, base):
    key = f"zip/{kind}{side}"
    add(
        part,
        "geom",
        name=key + suffix,
        type="mesh",
        mesh=key,
        group=3,
        mass=0,
        pos=(0.0, MOUTH * 0.001 if base else 0.0, 0.0),
        contype=PART if base else DETAIL,
        conaffinity=DETAIL if base else PART,
        condim=3,
        friction=(0.105, 0.00001, 0.00001),
        solref=(0.001, 1.0),
        solimp=(0.992, 0.9999, 0.000025),
    )


def _segment(parent, i, gap, shift):
    name = f"seam/{i}"
    strip = body(parent, name, (X[i], MOUTH + shift, gap))
    # Local longitudinal film flexure and cross-track shear. These are
    # relative to the loose pouch, never to the desk or a fixed fixture.
    add(
        strip,
        "joint",
        name=name + "/gap",
        type="slide",
        axis=(0.0, 0.0, 1.0),
        range=((CLOSED - 0.032 - gap) * 0.001, 0.001),
        stiffness=6.8,
        damping=0.09,
        armature=0.00018,
        solreflimit=(0.001, 1.0),
        solimplimit=(0.988, 0.999, 0.00003),
    )
    add(
        strip,
        "joint",
        name=name + "/shear",
        type="slide",
        axis=(0.0, 1.0, 0.0),
        range=(-0.00040, 0.00040),
        stiffness=245.0,
        damping=0.19,
        armature=0.00018,
        solreflimit=(0.001, 1.0),
    )
    inertia(strip, 0.000046, (0, 0, -0.083), (1.9, 2.67, 3.2))
    box(
        strip,
        name + "/film",
        (0, 0, -0.072),
        (PITCH - 0.015, HALF * 2, 0.144),
        category=DETAIL,
        mask=HANDS | FIXED,
        mu=0.42,
        ref=0.0013,
        condim=3,
    )
    for side in (-1, 1):
        tip = body(strip, name + f"/leaf{side}", (0.0, 0.0, 0.0))
        add(
            tip,
            "joint",
            name=name + f"/spread{side}",
            type="slide",
            axis=(0.0, side, 0.0),
            range=(-0.000012, 0.00044),
            stiffness=390.0,
            damping=0.265,
            armature=0.00018,
            solreflimit=(0.001, 1.0),
        )
        inertia(tip, 0.000006, (0.0, side * (SOCKET + 0.095), -0.72), (0.48, 2.68, 2.7))
        box(
            tip,
            name + f"/rail{side}",
            (0.0, side * (SOCKET + 0.125), -0.54),
            (PITCH - 0.02, 0.25, 0.85),
            category=DETAIL,
            mask=PART,
            mu=0.11,
            ref=0.001,
            condim=3,
        )
        _profile(tip, "hook", side, f"/{i}", False)


class ZipBag:
    category = "zip_bag"
    seconds = 40.0
    instruction = (
        "沿食品自封袋的袋口逐段压紧，松手后整条扣合，不能留缝。",
        "Press the entire zipper of the sandwich bag shut, leaving no gap after release.",
    )

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        self.center = np.r_[rng.uniform([416.0, -111.0], [480.0, 115.0]), 0.012]
        self.angle = float(rng.uniform(-np.pi, np.pi))
        phase = rng.uniform(0.0, 2 * np.pi)
        self.gap = (
            rng.uniform(3.26, 3.68)
            + 0.18 * np.sin(X * 0.055 + phase)
            + rng.normal(0.0, 0.04, COUNT)
        )
        self.shift = 0.022 * np.sin(X * 0.035 + phase) + rng.normal(0.0, 0.005, COUNT)
        self.layout = dict(
            version="sandwich-single-track-v1",
            center_mm=self.center.tolist(),
            yaw_rad=self.angle,
            gaps_mm=self.gap.tolist(),
            shear_mm=self.shift.tolist(),
        )
        self.pressed = np.zeros(COUNT, dtype=bool)
        self.flexed = np.zeros((COUNT, 2), dtype=bool)
        self.captured = np.zeros(COUNT, dtype=bool)
        self.stable = 0.0

    def assemble(self, root):
        _profiles(root)
        w = root.find("worldbody")
        table(w)
        pouch = body(w, "pouch", self.center, self.angle, free=True)
        inertia(pouch, 0.00219, (0.0, 10.0, 0.26), (45.0, 48.0, 64.0))
        box(
            pouch,
            "pouch/film",
            (0.0, 0.0, 0.03),
            (WIDTH, LENGTH, 0.06),
            category=PART,
            mask=HANDS | FIXED,
            mu=0.51,
            ref=0.0015,
            condim=3,
        )
        box(
            pouch,
            "pouch/strip",
            (0.0, MOUTH, 0.12),
            (SPAN, HALF * 2, 0.24),
            category=PART,
            mask=HANDS | FIXED,
            mu=0.33,
            ref=0.0015,
            condim=3,
        )
        for side in (-1, 1):
            box(
                pouch,
                f"pouch/stem{side}",
                (0.0, MOUTH + side * (WEB - 0.105), 0.62),
                (SPAN, 0.21, 0.81),
                category=PART,
                mask=DETAIL,
                mu=0.11,
                ref=0.001,
                condim=3,
            )
            _profile(pouch, "rib", side, "", True)
        for i in range(COUNT):
            _segment(pouch, i, self.gap[i], self.shift[i])

    def bind(self, m, d, arms):
        self.finger_bodies = finger_bodies(m, arms)
        self.pads = {i for a in arms for i in a.pads}
        self.index = {m.body(f"seam/{i}").id: i for i in range(COUNT)}
        self.pos = np.array(
            [
                [
                    m.joint(f"seam/{i}/" + k).qposadr[0]
                    for k in ("gap", "shear", "spread-1", "spread1")
                ]
                for i in range(COUNT)
            ]
        )
        self.geoms = {
            m.geom(f"zip/hook{side}/{i}").id: (i, j)
            for i in range(COUNT)
            for j, side in enumerate((-1, 1))
        }
        self.ribs = [m.geom(f"zip/rib{j}").id for j in (-1, 1)]
        self.root = m.body("pouch").id
        self.v = m.jnt_dofadr[m.body_jntadr[self.root]]

    def on_contact(self, m, d):
        gap, shear, inside, outside = (d.qpos[self.pos] * 1000.0).T
        gap = gap + self.gap
        offset = shear + self.shift
        active = np.zeros(COUNT, bool)
        pressing = np.zeros(COUNT, bool)
        contact = np.zeros((COUNT, 2), bool)
        for (a, b), (u, v) in zip(m.geom_bodyid[d.contact.geom], d.contact.geom):
            if a in self.finger_bodies and b in self.index:
                active[self.index[b]] = True
                pressing[self.index[b]] |= a in self.pads
            if b in self.finger_bodies and a in self.index:
                active[self.index[a]] = True
                pressing[self.index[a]] |= b in self.pads
            if u in self.geoms or v in self.geoms:
                i, j = self.geoms.get(u, self.geoms.get(v))
                contact[i, j] |= self.ribs[j] in (u, v)
        self.pressed |= pressing & (gap < 2.99)
        self.flexed |= (
            contact
            & (np.column_stack((inside, outside)) > 0.012)
            & self.pressed[:, None]
            & (gap[:, None] > 1.935)
        )
        engaged = (
            (gap > 1.63)
            & (gap < 2.008)
            & (np.abs(offset) < 0.14)
            & (inside < 0.108)
            & (outside < 0.064)
        )
        self.captured |= engaged & self.pressed & np.all(self.flexed, axis=1)
        # A station that separates must pass through the latching action again.
        reopened = gap > 2.59
        self.captured[reopened] = False
        self.flexed[reopened] = False
        self.pressed[reopened & ~pressing] = False
        return active, engaged, gap

    def measure(self, m, d, elapsed):
        active, engaged, gap = self.on_contact(m, d)
        caught = engaged & self.captured
        ok = (
            caught.all()
            and not active.any()
            and d.xmat[self.root, 8] > 0.96
            and np.max(np.abs(d.qvel[self.v : self.v + 3])) < 0.018
        )
        self.stable = self.stable + elapsed if ok else 0.0
        return dict(
            success=bool(self.stable >= 0.2),
            closed=int(caught.sum()),
            stations=COUNT,
            max_gap_mm=float(gap.max()),
            open_length_mm=float((~caught).sum() * PITCH),
            touched=int(self.pressed.sum()),
            released=not bool(active.any()),
            seated=int(engaged.sum()),
            stable_s=self.stable,
        )
