"""Folded Simon shirt with an articulated upper placket and a sewn button.

One free garment, with passive shoulder, panel and placket hinges. This is
a reduced-order model of the folds, not a finite-element fabric simulation.
"""

import math

import numpy as np

from .finger_contact import finger_bodies
from .parts import add, body, box, cylinder, inertia, relative, table
from .roster import DETAIL, FIXED, HANDS, PART, yaw

# Dimensions in mm, see shirt_assets/SOURCE.md for construction and assumptions.
NECK = 400.0
STAND = NECK * 0.08
COLLAR = STAND * 1.2 * 1.03
WIDTH, FACING = 0.05 * NECK, 0.08 * NECK
PITCH = 600.0 * (1.0 - 0.02) / 7.0
LENGTH = 74.0
BUTTON = 11.0
THICK = 2.0
SLOT = 15.0
RIB = 7.5
THREAD_R = 0.55
GAP = 2 * THREAD_R + 0.20
HUB_Z = 3.2
CONTACT_MM = 0.03
CLOTH, STACK = 1.05, 4.2
BACK = 64
DYE = ".135 .257 .401 1"
HEM = ".198 .362 .54 1"
PEARL = ".93 .887 .768 1"


def _fabric(node, key, p, size, color=HEM, role=DETAIL, angle=0.0):
    mask = FIXED | HANDS | BACK | (PART if role == DETAIL else DETAIL)
    if role == BACK:
        mask = FIXED | HANDS | PART | DETAIL
    box(node, key, p, size, category=role, mask=mask, a=angle, mu=0.52, ref=0.002, condim=3).set(
        "rgba", color
    )


def _hinge(node, key, origin, axis, limits, k=0.002, drag=0.00012, rotor=0.0000008):
    add(
        node,
        "joint",
        name=key,
        type="hinge",
        axis=axis,
        pos=np.asarray(origin) * 0.001,
        range=limits,
        stiffness=k,
        damping=drag,
        armature=rotor,
        solreflimit=(0.002, 1.0),
    )


def _folded_back(w, scene):
    shirt = body(w, "shirt", scene.center, scene.yaw, free=True)
    inertia(shirt, 0.104, (0, 26, 5.8), (103.0, 78.0, 128.0))
    _fabric(shirt, "shirt/back", (0, 16, STACK / 2), (270, 348, STACK), DYE, BACK)
    # Stand length 408 mm at the selected neck. The open ends meet the fronts.
    theta = np.linspace(-math.pi / 2 + 0.16, 1.5 * math.pi - 0.16, 23)
    for j, (a, b) in enumerate(zip(theta, theta[1:])):
        x, y = 72 * math.cos(a), 138 + 61 * math.sin(a)
        u, v = 72 * math.cos(b), 138 + 61 * math.sin(b)
        # The collar stand tapers into the two overlapping placket ends.
        taper = 7.0 if j < 2 or j >= 20 else 0.0
        _fabric(
            shirt,
            f"collar/{j}",
            ((x + u) / 2, (y + v) / 2, STACK + STAND / 2 + 3.0 + taper / 2),
            (math.hypot(u - x, v - y), 3.0, STAND - taper),
            HEM,
            BACK,
            math.atan2(v - y, u - x),
        )
    for side in (-1, 1):
        _fabric(
            shirt,
            f"collar/tip{side}",
            (side * 43.0, 66.0, 18.0),
            (26.0, 45.0, 2.3),
            HEM,
            BACK,
            -side * 0.25,
        )
    return shirt


def _front(shirt, side, name, angle):
    width = WIDTH if side == -1 else FACING
    role = PART if side == -1 else DETAIL
    pivot = np.array([side * 108.0, 169.0, 0.0])
    turn = side * angle
    offset = pivot - yaw(turn) @ pivot
    offset[2] = STACK + CLOTH / 2 + 0.04
    # A passive yaw fold at each shoulder lets the two fronts hang differently.
    panel = body(shirt, name + "/panel", offset, turn)
    _hinge(
        panel,
        name + "/spread",
        pivot,
        (0, 0, side),
        (-angle - 0.08, 0.43 - angle),
        k=0.0,
        drag=0.0026,
        rotor=0.00002,
    )
    inertia(panel, 0.022, (side * 94.0, 8.0, 0.0), (96.0, 25.0, 99.0))
    hinge = width * 0.5 + 35.0
    _fabric(
        panel,
        name + "/outer",
        (side * (hinge + 135.0) / 2, -31.0, 0.0),
        (135.0 - hinge, 230.0, CLOTH),
        HEM,
        role,
    )
    _fabric(panel, name + "/shoulder", (side * 103.0, 124.0, 0.0), (64.0, 80.0, CLOTH), HEM, role)
    roll = body(panel, name + "/roll", (0, 0, 0))
    _hinge(roll, name + "/roll-seam", (side * hinge, 0, 0), (0, side, 0), (-0.39, 1.45))
    inertia(roll, 0.006, (side * (hinge - 17.5), -31.0, 0.0), (66.4, 10.13, 67.16))
    _fabric(
        roll, name + "/gore", (side * (hinge - 17.5), -31.0, 0.0), (35.0, 230.0, CLOTH), HEM, role
    )
    strip = body(roll, name, (0.0, 0.0, 0.0))
    _hinge(
        strip,
        name + "/seam",
        (side * width / 2, 0, 0),
        (0, side, 0),
        (-1.46, 1.46),
        k=0.0016,
        drag=0.000073,
    )
    # Upper and lower continuations can curl independently of the active slit.
    for j, (a, b, s) in enumerate(((LENGTH / 2, 84.0, 1.0), (-146.0, -LENGTH / 2, -1.0))):
        key = name + ("/neck" if not j else "/tail")
        end = body(strip, key, (0, 0, 0))
        _hinge(
            end,
            key + "/crease",
            (0, s * LENGTH / 2, 0),
            (s, 0, 0),
            (-1.41, 1.41),
            k=0.00096,
            drag=0.000064,
        )
        inertia(
            end,
            0.0019 if j == 0 else 0.0034,
            (0, (a + b) / 2, 0),
            ((b - a) * 0.29, width * 0.29, math.hypot(b - a, width) * 0.29),
        )
        _fabric(end, key + "/cloth", (0, (a + b) / 2, 0), (width, b - a, CLOTH), HEM, role)
        if j and side == -1:
            # Adjacent fastener. This passive button can obstruct a careless
            # fold but never satisfies the active upper opening's detector.
            cylinder(
                end,
                "band/second",
                (0.0, -PITCH, HUB_Z + CLOTH / 2),
                BUTTON / 2,
                THICK,
                category=PART,
                mask=FIXED | HANDS | DETAIL | BACK,
                mu=0.42,
                ref=0.0017,
            ).set("rgba", PEARL)
    return strip


class Shirt:
    category = "shirt"
    seconds = 55.0
    instruction = (
        "将靠近衣领的那颗门襟纽扣穿过对应扣眼，扣好后松手。",
        "Fasten the front button nearest the collar through its slit and let go.",
    )

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        self.center = [*rng.uniform((414.0, -91.0), (486.0, 91.0)).tolist(), 0.04]
        self.yaw = float(rng.uniform(-math.pi, math.pi))
        self.spreads = rng.uniform(0.167, 0.296, 2)
        self.draped = bool(rng.random() < 0.62)
        if self.draped:
            # Fronts laid across one another but still unfastened. The other
            # starts retain the wide open spread of the folded shirt.
            a, b = rng.uniform(-0.020, 0.020), rng.uniform(-0.009, 0.009)
            self.spreads = np.array([a - b, a + b])
        self.layout = dict(
            version="simon-folded-4",
            draped=self.draped,
            center_mm=self.center,
            yaw_rad=self.yaw,
            spread_rad=self.spreads.tolist(),
            neck_mm=NECK,
            widths_mm=[WIDTH, FACING],
            button_d_mm=BUTTON,
            slit_mm=SLOT,
            pitch_mm=PITCH,
            gap_mm=GAP,
            thread_d_mm=2 * THREAD_R,
        )
        self.touched = self.entered = self.through = self.damaged = False
        self.hold = 0.0
        self.peak = np.zeros(2)
        self.penetration = 0.0

    def initial(self, m, d):
        if self.draped:
            # A loose fold above the button at release. Gravity settles both
            # plackets before the first observation. No constraint or actuator.
            d.joint("facing/roll-seam").qpos[0] = 0.195
            d.joint("facing/seam").qpos[0] = -0.195

    def assemble(self, root):
        w = root.find("worldbody")
        table(w)
        shirt = _folded_back(w, self)
        a, b = [
            _front(shirt, s, name, angle)
            for s, name, angle in zip((-1, 1), ("band", "facing"), self.spreads)
        ]
        self.plackets(a, b)

    @staticmethod
    def plackets(a, b):
        inertia(a, 0.005, (0, 0, 0), (21.4, 5.8, 22.1))
        box(
            a,
            "band/cloth",
            (0, 0, 0),
            (WIDTH, LENGTH, CLOTH),
            category=PART,
            mask=DETAIL | FIXED | HANDS | BACK,
            mu=0.57,
            ref=0.002,
        ).set("rgba", DYE)
        stud = body(a, "button", (0, 0, CLOTH / 2))
        add(
            stud,
            "joint",
            name="button/sewn",
            type="hinge",
            axis=(0, 1, 0),
            range=(-1.32, 1.32),
            stiffness=0.00036,
            damping=0.000013,
            armature=0.00000017,
        )
        inertia(stud, 0.00034, (0, 0, HUB_Z), (2.82, 2.82, 3.9))
        opt = dict(category=PART, mask=DETAIL | FIXED | HANDS | BACK, mu=0.42, ref=0.0017)
        cylinder(stud, "button/thread", (0, 0, 1.14), THREAD_R, 2.28, **opt).set("rgba", DYE)
        cylinder(stud, "button/disc", (0, 0, HUB_Z), BUTTON / 2, THICK, **opt).set("rgba", PEARL)
        # Frame consists of four non-overlapping fabric patches around the slit.
        inertia(b, 0.006, (0, 0, 0), (22.0, 9.8, 24.0))
        for side in (-1, 1):
            _fabric(
                b,
                f"facing/end{side}",
                (0, side * (LENGTH + SLOT) * 0.25, 0),
                (FACING, (LENGTH - SLOT) * 0.5, CLOTH),
            )
            _fabric(
                b,
                f"facing/edge{side}",
                (side * (FACING / 2 + RIB) * 0.5, 0, 0),
                (FACING / 2 - RIB, SLOT, CLOTH),
            )
            lip = body(b, f"lip{side}", (side * RIB, 0, 0))
            # In-plane gathering of a reinforced buttonhole edge, independent
            # of out-of-plane rolling. Both directions are passive. The lip
            # overlaps the surrounding patch when that cloth is gathered.
            add(
                lip,
                "joint",
                name=f"lip{side}/give",
                type="slide",
                axis=(side, 0, 0),
                range=(-0.000035, 0.00594),
                stiffness=12.0,
                damping=0.125,
                armature=0.00023,
                solreflimit=(0.001, 1.0),
            )
            add(
                lip,
                "joint",
                name=f"lip{side}/fold",
                type="hinge",
                axis=(0, side, 0),
                range=(-0.75, 0.75),
                stiffness=0.00063,
                damping=0.000023,
                armature=0.00000022,
            )
            length = RIB - GAP / 2
            inertia(lip, 0.00024, (-side * length / 2, 0, 0), (4.34, 2.09, 4.81))
            box(
                lip,
                f"lip{side}/cloth",
                (-side * length / 2, 0, 0),
                (length, SLOT, CLOTH),
                category=DETAIL,
                mask=PART | HANDS | FIXED | BACK,
                mu=0.24,
                ref=0.002,
                condim=3,
                spin=0.00011,
            ).set("rgba", DYE)

    def bind(self, m, d, arms):
        self.finger_bodies = finger_bodies(m, arms)
        self.ids = {m.body(k).id for k in ("lip-1", "lip1", "facing", "button", "band")}
        self.lips = {m.body(k).id for k in ("lip-1", "lip1")}
        self.disc = m.geom("button/disc").id
        self.pads = {p for a in arms for p in a.pads}
        self.give = [int(m.joint(f"lip{s}/give").qposadr[0]) for s in (-1, 1)]
        self.fold = [int(m.joint(f"lip{s}/fold").qposadr[0]) for s in (-1, 1)]
        self.fabric = {m.body(k).id for k in getattr(self, "object_links", ())} | self.ids
        self.panels = [m.body(k).id for k in ("band", "facing")]

    def on_contact(self, m, d):
        # Substep guard against a rigid disc tunnelling through a thin patch.
        if d.ncon:
            ids = np.any(d.contact.geom == self.disc, axis=1)
            if ids.any():
                self.penetration = max(self.penetration, -1000.0 * float(d.contact.dist[ids].min()))
        self.damaged |= self.penetration > 0.25

    def measure(self, m, d, elapsed):
        self.on_contact(m, d)
        origin, Q = relative(d, "facing", "button")
        axis = Q[:, 2]
        p = origin + HUB_Z * axis
        touch = lip = held = False
        for i, j in d.contact.geom:
            a, b = m.geom_bodyid[i], m.geom_bodyid[j]
            touch |= (a in self.pads and b in self.ids) or (b in self.pads and a in self.ids)
            held |= (a in self.finger_bodies and b in self.fabric) or (
                b in self.finger_bodies and a in self.fabric
            )
            lip |= (i == self.disc and b in self.lips) or (j == self.disc and a in self.lips)
        self.touched |= touch
        angles = d.qpos[self.fold]
        fold = np.abs(angles)
        travel = d.qpos[self.give] * 1000.0
        self.peak = np.maximum(self.peak, travel)
        self.damaged |= bool(max(fold) > 0.86 or max(travel) > 6.18)
        aligned = abs(p[0]) < RIB and abs(p[1]) < SLOT / 2
        if not aligned or p[2] < -6.0 or origin[2] > 2.0:
            self.entered = self.through = False
        elif self.touched and lip and p[2] < 0.0 and max(fold) > 0.12:
            self.entered = True
        # Whole disc must clear the facing, even at its low tilted edge.
        low = p[2] - 0.5 * (THICK * abs(axis[2]) + BUTTON * math.hypot(*axis[:2]))
        above = low >= CLOTH / 2 - CONTACT_MM
        below = origin[2] <= -CLOTH / 2 + CONTACT_MM
        if self.entered and above and below and axis[2] > 0.65:
            self.through = True
        retained = False
        if (
            self.through
            and above
            and below
            and axis[2] > 0.94
            and max(fold) < 0.45
            and max(travel) < 0.39
        ):
            # Intersect the sewn shank with the facing mid-plane. Include
            # its projected radius and the lip rotations on both sides.
            slope = axis[:2] / axis[2]
            xy = origin[:2] - origin[2] * slope
            extent = THREAD_R * np.sqrt(1.0 + slope * slope) + CLOTH / 2 * np.abs(slope)
            span = RIB - GAP / 2
            edges = RIB + travel - span * np.cos(angles) - CLOTH / 2 * np.sin(fold)
            high = max(span * np.sin(angles) + CLOTH / 2 * np.cos(angles))
            retained = (
                low >= high - CONTACT_MM
                and -xy[0] + extent[0] <= edges[0] + CONTACT_MM
                and xy[0] + extent[0] <= edges[1] + CONTACT_MM
                and abs(xy[1]) + extent[1] <= SLOT / 2 + CONTACT_MM
            )
        still = all(
            np.linalg.norm(d.cvel[i, 3:]) < 0.008 and np.linalg.norm(d.cvel[i, :3]) < 0.2
            for i in self.panels
        )
        ok = retained and not held and still and not self.damaged
        self.hold = self.hold + elapsed if ok else 0.0
        return dict(
            success=self.hold >= 0.2,
            touched=self.touched,
            entered=self.entered,
            through=self.through,
            released=not held,
            retained=bool(retained),
            damaged=self.damaged,
            stable_s=self.hold,
            offset_mm=p.tolist(),
            disc_low_mm=float(low),
            spread_mm=travel.tolist(),
            peak_spread_mm=self.peak.tolist(),
            penetration_mm=self.penetration,
            fold_deg=np.degrees(fold).tolist(),
        )
