"""One loose 1U cap on a fully mobile 75% keyboard. See keycap_assets/sources.md.

Dimensions in millimetres. Parts approximate a MIMKB-83 with blank KeyV2
DSA caps and a simplified MX switch; only the vacant key is articulated.
"""

import math

import numpy as np

from .finger_contact import finger_bodies
from .parts import add, azimuth, body, box, inertia, relative, table, wrap
from .roster import DETAIL, FIXED, HANDS, PART, yaw

# Plate plane is the reference for MX. STEP solid 8 height above solid 7.
BOARD = (318.782, 140.425, 14.0)
SWITCH = 5.565
TINE = 3.62
PITCH = 19.05
BASE = 18.24
TOP = 12.24
HEIGHT = 8.1
INNER_SLOP = 0.50
SLOT_X = (1.15 + INNER_SLOP / 3.0) / 2.0
SLOT_Y = (1.25 + INNER_SLOP / 3.0) / 2.0
SLOT_END = (4.03 + INNER_SLOP) / 2.0
# No legends on these unsculpted blanks. Either 180-degree orientation fits.
BOARD_COLOR = ".12 .142 .175 1"
SHROUD = ".075 .086 .108 1"
STEM = ".71 .147 .097 1"
CAP = ".96 .53 .165 1"
IVORY = ".865 .845 .777 1"
SLATE = ".36 .417 .48 1"


def _keys():
    """Centres of the 83 populated plate cutouts in the board frame."""
    rows = [
        [(-146.12 + PITCH * i, 1.0) for i in range(13)] + [(120.65, 1.0), (139.70, 1.0)],
        [(-146.12 + PITCH * i, 1.0) for i in range(13)] + [(111.13, 2.0), (139.70, 1.0)],
        [(-141.36, 1.5)] + [(-117.54 + PITCH * i, 1.0) for i in range(12)] + [(139.70, 1.0)],
        [(-138.98, 1.75)] + [(-112.78 + PITCH * i, 1.0) for i in range(12)] + [(139.70, 1.0)],
        [(-143.74, 1.25)]
        + [(-122.31 + PITCH * i, 1.0) for i in range(11)]
        + [(94.46, 1.75), (120.65, 1.0), (139.70, 1.0)],
        [(-143.74, 1.25), (-119.92, 1.25), (-96.11, 1.25), (-24.68, 6.25)]
        + [(x, 1.0) for x in (44.73, 63.78, 82.83, 101.6, 120.65, 139.70)],
    ]
    for row, keys in enumerate(rows):
        for col, (x, units) in enumerate(keys):
            yield row, col, x + 3.391, 41.81 - PITCH * row, units


def _part(node, name, xyz, size, color, **kw):
    # Board and stem are distinct collision groups from the loose key.
    category = kw.pop("category", DETAIL)
    mask = FIXED | HANDS | (DETAIL if category == PART else PART)
    g = box(node, name, xyz, size, category=category, mask=mask, **kw)
    g.set("rgba", color)


def _keyboard(w, scene):
    keyboard = body(w, "keyboard", scene.board, scene.angle, free=True)
    inertia(keyboard, 0.695, (0.0, 0.0, 12.5), (41.5, 92.5, 101.0))
    _part(keyboard, "keyboard/case", (0.0, 0.0, 7.0), BOARD, BOARD_COLOR, mu=0.61)
    deck = BOARD[2]
    _part(keyboard, "keyboard/rear", (0.0, 61.4, deck + 3.0), (BOARD[0], 17.6, 6.0), BOARD_COLOR)
    for row, col, x, y, units in _keys():
        if (row, col) == scene.target:
            continue
        name = f"keyboard/{row}/{col}"
        _part(keyboard, name + "/socket", (x, y, deck + SWITCH / 2), (13.98, 13.98, SWITCH), SHROUD)
        # Tapered proxy for already-installed neighbours. They move with the
        # chassis and physically block a misdirected gripper or loose cap.
        for i, size in enumerate((BASE, TOP + 2.0)):
            _part(
                keyboard,
                name + f"/{i}",
                (x, y, deck + SWITCH + HEIGHT * (0.25 + 0.5 * i)),
                (size + (units - 1) * PITCH, size, HEIGHT / 2),
                SLATE if units > 1 or col == 0 or row == 0 or col == 14 else IVORY,
            )
    # ISO return key, lower and upper lobes on the two letter rows.
    for i, (x, y, unit) in enumerate(((119.3, 3.71, 1.5), (121.6, -15.34, 1.25))):
        _part(
            keyboard,
            f"keyboard/return{i}",
            (x, y, deck + SWITCH + HEIGHT / 2),
            (TOP + 2.0 + PITCH * (unit - 1), BASE, HEIGHT),
            SLATE,
        )

    x, y = scene.xy
    # Hollow upper housing, leaving space for the slider and the split socket.
    for i, (outer, bottom, top) in enumerate(((6.52, 0.0, 1.70), (5.40, 1.70, SWITCH))):
        for s in (-1, 1):
            z = deck + (bottom + top) * 0.5
            _part(
                keyboard,
                f"keyboard/rim{i}/x{s}",
                (x + s * (outer + 3.60) * 0.5, y, z),
                (outer - 3.60, outer * 2, top - bottom),
                SHROUD,
            )
            _part(
                keyboard,
                f"keyboard/rim{i}/y{s}",
                (x, y + s * (outer + 2.78) * 0.5, z),
                (7.20, outer - 2.78, top - bottom),
                SHROUD,
            )
    switch = body(keyboard, "switch", (x, y, deck + SWITCH))
    add(
        switch,
        "joint",
        name="switch/press",
        type="slide",
        axis="0 0 -1",
        range="0 .004",
        stiffness=85.0,
        springref=-0.003,
        damping=0.27,
        solreflimit=".001 1",
        solimplimit=".98 .999 .00003",
    )
    inertia(switch, 0.0012, (0.0, 0.0, 0.52), (1.8, 2.0, 2.1))
    _part(switch, "switch/stop", (0.0, 0.0, -0.165), (7.20, 5.56, 0.33), STEM, mu=0.38)
    for axis, size in (("horizontal", (4.50, 1.15)), ("vertical", (1.35, 4.50))):
        _part(
            switch,
            "switch/" + axis,
            (0.0, 0.0, TINE / 2),
            (*size, TINE),
            STEM,
            mu=0.43,
            condim=3,
            ref=0.001,
        )


def _loose_cap(w, scene):
    cap = body(w, "keycap", scene.source, scene.heading, free=True)
    inertia(cap, 0.00086, (0.0, 0.0, 4.54), (5.46, 5.46, 6.64))

    def plastic(node, name, xyz, size, **kw):
        _part(
            node,
            "keycap/" + name,
            xyz,
            size,
            CAP,
            category=PART,
            ref=0.001,
            condim=3,
            mu=0.43,
            **kw,
        )

    # Three wall sections approximate the crown taper. Retain the open skirt;
    # a filled box here would jam against the switch as soon as it was pressed.
    for i in range(3):
        step = HEIGHT / 3
        span = BASE - 2 * i
        for sign in (-1, 1):
            u = sign * (span - 1.5) / 2
            z = (i + 0.5) * step
            plastic(cap, f"skirt{i}/x{sign}", (u, 0.0, z), (1.5, span, step))
            plastic(cap, f"skirt{i}/y{sign}", (0.0, u, z), (span - 3.0, 1.5, step))
    plastic(cap, "crown", (0.0, 0.0, HEIGHT - 0.5), (TOP, TOP, 1.0))
    plastic(cap, "socket", (0.0, 0.0, 5.55), (6.5, 4.8, 3.1))

    # The KeyV2 split socket has two compliant sides. They can separate under
    # contact, independently of the switch. Springs act *only* inside the cap.
    for sign in (-1, 1):
        name = f"cheek{sign}"
        half = body(cap, "keycap/" + name, (0.0, 0.0, 0.0))
        add(
            half,
            "joint",
            name="keycap/" + name + "/flex",
            type="slide",
            axis=(sign, 0, 0),
            range="0 .00035",
            stiffness=4600.0,
            damping=2.4,
            armature=0.002,
            solreflimit=".001 1",
            solimplimit=".97 .999 .00002",
        )
        inertia(half, 0.00007, (sign * 2.0, 0.0, 2.0), (1.85, 1.53, 1.65))
        # Top section and a wider socket mouth (KeyV2's 0.4 x 0.5 mm bevel).
        for i, bevel in enumerate((0.4, 0.2, 0.0)):
            z, h = ((0.125, 0.25), (0.375, 0.25), (2.25, 3.5))[i]
            u, v, end = SLOT_X + bevel, SLOT_Y + bevel, SLOT_END + bevel
            plastic(
                half, f"{name}/end{i}", (sign * (3.25 + end) / 2, 0.0, z), (3.25 - end, 4.80, h)
            )
            for s in (-1, 1):
                plastic(
                    half,
                    f"{name}/jaw{i}/{s}",
                    (sign * (u + end) / 2, s * (v + 2.4) / 2, z),
                    (end - u, 2.4 - v, h),
                )


class Keycap:
    category = "keycap"
    seconds = 35.0
    instruction = (
        "将桌面上的空白键帽装到键盘空缺的十字轴上，压下后松手，确认回弹。",
        "Fit the blank cap on the exposed cross stem, press and release it.",
    )

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        sites = [k[:4] for k in _keys() if k[4] == 1 and abs(k[2]) < 128.0]
        for _ in range(1500):
            self.angle = float(rng.uniform(-math.pi, math.pi))
            self.board = [float(rng.uniform(432, 521)), float(rng.uniform(-92, 92)), 0.015]
            row, col, x, y = sites[int(rng.integers(len(sites)))]
            rot = yaw(self.angle)[:2, :2]
            if self.board[0] - 0.5 * np.abs(rot[0]) @ BOARD[:2] < 313.0:
                continue
            target = self.board[:2] + rot @ [x, y]
            if not (325 < target[0] < 508 and abs(target[1]) < 173):
                continue
            pos = rng.uniform((326, -186), (507, 186))
            gaps = np.abs(rot.T @ (pos - self.board[:2])) - np.array(BOARD[:2]) * 0.5
            if np.linalg.norm(gaps.clip(min=0.0)) > 29.0:
                break
        else:
            raise RuntimeError("unable to place keyboard and loose cap")
        self.target = (row, col)
        self.xy = (x, y)
        self.source = [*pos.tolist(), 0.015]
        self.heading = float(rng.uniform(-math.pi, math.pi))
        self.layout = dict(
            keyboard=self.board,
            keyboard_yaw=self.angle,
            keycap=self.source,
            keycap_yaw=self.heading,
            target_row_col=list(self.target),
            stem_xy_mm=list(self.xy),
            source_revision="mimkb-keyv2-mx-v1",
            variant=row,
        )
        self.lifted = self.pressed = self.neighbor_touch = False
        self.max_travel = 0.0
        self.dwell = 0.0

    def assemble(self, root):
        w = root.find("worldbody")
        table(w)
        _keyboard(w, self)
        _loose_cap(w, self)

    def bind(self, m, d, arms):
        self.finger_bodies = finger_bodies(m, arms)
        self.pads = {p for arm in arms for p in arm.pads}
        self.parts = {m.body(k).id for k in ("keycap", "keycap/cheek-1", "keycap/cheek1")}
        self.key = m.body("switch").id
        self.floor = m.geom("desk/top").id
        self.board_id = m.body("keyboard").id
        self.neighbors = {
            i
            for i in range(m.ngeom)
            if m.geom_bodyid[i] == self.board_id
            and (
                m.geom(i).name.startswith("keyboard/return")
                or m.geom(i).name.split("/")[-1] in ("0", "1")
            )
        }
        self.travel = int(m.joint("switch/press").qposadr[0])
        self.flex = [int(m.joint(f"keycap/cheek{s}/flex").qposadr[0]) for s in (-1, 1)]
        self.vel = int(m.joint("keycap/free").dofadr[0])

    def measure(self, m, d, elapsed):
        p, R = relative(d, "switch", "keycap")
        xy = float(np.linalg.norm(p[:2]))
        twist = abs(wrap(azimuth(R)))
        twist = min(twist, 180.0 - twist)
        tilt = math.degrees(math.acos(float(np.clip(R[2, 2], -1.0, 1.0))))
        travel = 1000.0 * float(d.qpos[self.travel])
        self.max_travel = max(self.max_travel, travel)
        spread = 1000.0 * d.qpos[self.flex]
        touched, stem_contact = set(), set()
        grounded = False
        for g, h in d.contact.geom:
            a, b = m.geom_bodyid[g], m.geom_bodyid[h]
            if (a in self.finger_bodies and h in self.neighbors) or (
                b in self.finger_bodies and g in self.neighbors
            ):
                self.neighbor_touch = True
            if (a == self.board_id and h == self.floor) or (b == self.board_id and g == self.floor):
                grounded = True
            if a in self.parts or b in self.parts:
                cap, other = (a, b) if a in self.parts else (b, a)
                touched.add(other)
                if other == self.key:
                    stem_contact.add(cap)
        holding = bool(self.pads & touched)
        if holding and d.body("keycap").xpos[2] > 0.004:
            self.lifted = True
        seated = bool(
            xy < 0.15
            and abs(p[2]) < 0.19
            and twist < 3.0
            and tilt < 2.5
            and len(stem_contact) >= 2
            and np.max(np.abs(spread)) < 0.15
        )
        if self.lifted and seated and holding and travel > 2.0:
            self.pressed = True
        stable = (
            np.linalg.norm(d.qvel[self.vel : self.vel + 3]) < 0.005
            and np.linalg.norm(d.qvel[self.vel + 3 : self.vel + 6]) < 0.15
        )
        released = self.finger_bodies.isdisjoint(touched)
        returned = abs(travel) < 0.18
        ok = self.pressed and released and grounded and returned and seated and stable
        self.dwell = self.dwell + elapsed if ok else 0.0
        return dict(
            success=bool(self.dwell >= 0.18),
            lifted=self.lifted,
            seated=seated,
            pressed=self.pressed,
            released=released,
            returned=returned,
            lateral_mm=xy,
            axial_mm=float(p[2]),
            tilt_deg=tilt,
            twist_deg=twist,
            travel_mm=travel,
            flex_mm=spread.tolist(),
            stable_s=self.dwell,
            grounded=bool(grounded),
            max_travel_mm=self.max_travel,
            pad_touched_neighbor=self.neighbor_touch,
        )
