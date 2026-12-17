"""An opening, free-standing cupboard. Drawings in cabinet_assets/SOURCE.md.

X across the door, positive Y towards the person, Z up, drawing units mm.
Only contact with the supplied flat key drives the two moving bolts. The
panel and the cabinet are free to move. No action is applied to the key.
"""

from math import atan2, cos, degrees, pi, radians, sin

import numpy as np

from .cabinet_drawing import (
    AXIS,
    BOW,
    BOW_HOLE,
    BOW_R,
    DEPTH,
    DRIVE,
    PIN_X,
    PIN_Z,
    PLATES,
    SLIDE_X,
    THICK,
    bit_runs,
)
from .parts import add, body, box, cylinder, inertia, relative
from .roster import DETAIL, FIXED, HANDS, PART, yaw

CASE, BOLT, ROTOR = 64, 128, 256
BRASS = ".59 .341 .113 1"
IRON = ".15 .166 .164 1"
WOOD = ".29 .172 .094 1"
YZ = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])


def contact(role):
    mask = FIXED | HANDS
    if role == CASE:
        mask |= BOLT | PART
    elif role == BOLT:
        mask |= CASE | PART
    elif role == PART:
        mask |= CASE | DETAIL | ROTOR | BOLT
    else:
        mask |= PART
    return dict(
        category=role,
        mask=mask,
        mu=0.52 if role == PART else 0.27,
        ref=0.00135,
        condim=4,
        spin=0.00012,
        roll=0.000008,
    )


def brick(p, k, x1, x2, y1, y2, z1, z2, role=DETAIL, shade=WOOD):
    box(
        p,
        k,
        ((x1 + x2) / 2, (y1 + y2) / 2, (z1 + z2) / 2),
        (x2 - x1, y2 - y1, z2 - z1),
        **contact(role),
    ).set("rgba", shade)


def outer(w, scene):
    home = body(w, "carcase", scene.origin, scene.angle, free=True)
    inertia(home, 3.4, (0, -84, 276), (164.0, 178.0, 125.0))
    # The jamb openings admit each bolt with a small running gap. Two
    # continuous full-depth sides stand directly on the floor.
    for s in (-1, 1):
        a, b = sorted((s * 177.8, s * 190.5))
        for k, (y, Y, z, Z) in enumerate(
            [
                (-152.4, 0, 0, AXIS - 6.0),
                (-152.4, 0, AXIS + 6.0, 522),
                (-152.4, DRIVE - 2.53, AXIS - 6.0, AXIS + 6.0),
                (DRIVE + 2.53, 0, AXIS - 6.0, AXIS + 6.0),
            ]
        ):
            brick(home, f"jamb/{s}/{k}", a, b, y, Y, z, Z, CASE)
    brick(home, "case/back", -177.8, 177.8, -152.4, -146.0, 81.0, 522.0, CASE)
    for i, z in enumerate((74.9, 245.0, 389.0)):
        brick(home, f"case/shelf{i}", -177.8, 177.8, -146.0, -32.0, z, z + 12.7, CASE)
    brick(home, "case/top", -208.0, 208.0, -155.0, 10.0, 522.0, 534.7, CASE)
    brick(home, "case/divider", 49.0, 61.7, -146.0, -32.0, 87.6, 389.0, CASE)
    return home


def door(home):
    door = body(home, "door", (0.0, 0.0, 0.0))
    add(
        door,
        "joint",
        name="door/swing",
        type="hinge",
        axis=(0, 0, 1),
        pos=(-0.17745, 0.0018, 0.0),
        range=(0.0, 1.46),
        damping=0.031,
        frictionloss=0.019,
        solreflimit=(0.001, 1.0),
    )
    inertia(door, 1.19, (0.0, -9.0, 307.0), (132.0, 170.45, 108.0))
    for s in (-1, 1):
        a, b = sorted((s * 126.5, s * 176.5))
        brick(door, f"door/stile{s}", a, b, -19.05, 0.0, 88.9, 520.7)
        a, b = sorted((s * 8.6, s * 126.5))
        brick(door, f"door/rail{s}", a, b, -19.05, 0.0, 88.9, 152.4)
    brick(door, "door/bottom", -8.6, 8.6, -19.05, 0.0, 88.9, AXIS - 8.6)
    brick(door, "door/upper", -8.6, 8.6, -19.05, 0.0, AXIS + 8.6, 152.4)
    brick(door, "door/crest", -126.5, 126.5, -19.05, 0.0, 469.9, 520.7)
    brick(door, "door/panel", -126.5, 126.5, -15.0, -2.7, 152.4, 469.9)
    # A conventional cabinet pull on the latch stile, accessible to the
    # second hand. Pulling the key by its bow is also physically possible.
    for z in (132.0, 208.0):
        cylinder(door, f"pull/{int(z)}", (150.0, 11.0, z), 4.0, 22.0, Q=YZ, **contact(DETAIL)).set(
            "rgba", IRON
        )
    cylinder(door, "door/pull", (150.0, 22.0, 170.0), 5.0, 82.0, **contact(DETAIL)).set(
        "rgba", IRON
    )
    return door


def slot(p, label, y0, y1, half_w, half_h, role, ward=False):
    # A pair of opposed shoulders and the two faces of a diametral slit.
    # At each plate, allow the waisted section of the key to turn.
    for s in (-1, 1):
        a, b = sorted((s * half_w, s * 8.62))
        brick(p, f"{label}/edge{s}", a, b, y0, y1, -8.62, 8.62, role, IRON)
        a, b = sorted((s * half_h, s * 8.62))
        if not ward:
            brick(p, f"{label}/face{s}", -half_w, half_w, y0, y1, a, b, role, IRON)
        else:
            for q in (-1, 1):
                u, v = sorted((q * 2.43, q * half_w))
                brick(p, f"{label}/face{s}/{q}", u, v, y0, y1, a, b, role, IRON)
            a, b = sorted((s * 2.83, s * 8.62))
            brick(p, f"{label}/hub{s}", -2.43, 2.43, y0, y1, a, b, role, IRON)


def works(root, p):
    housing = body(p, "escutcheon", (0, 0, AXIS))
    for j, y in enumerate(PLATES):
        slot(housing, "plate/" + str(j), y - 0.5, y + 0.5, 4.08, 1.48, DETAIL, True)
    brick(housing, "socket/back", -9.0, 9.0, -28.0, -DEPTH, -9.0, 9.0, DETAIL, IRON)
    guide = body(housing, "guide", (0, 0, 0))
    add(
        guide,
        "joint",
        name="guide/rot",
        type="hinge",
        axis=(0, -1, 0),
        frictionloss=0.000065,
        damping=0.000015,
        armature=0.00000075,
    )
    inertia(guide, 0.0046, (0.0, -3.0, 0.0), (4.9, 5.7, 4.9))
    slot(guide, "guide", -6.2, 1.0, 4.06, 1.39, ROTOR)
    drum = body(housing, "drum", (0, 0, 0))
    add(
        drum,
        "joint",
        name="drum/rot",
        type="hinge",
        axis=(0, -1, 0),
        range=(0.0, radians(90.0)),
        frictionloss=0.00064,
        damping=0.00034,
        armature=0.0000027,
        solreflimit=(0.001, 1.0),
    )
    inertia(drum, 0.010, (0.0, DRIVE, 0.0), (6.7, 8.5, 6.7))
    slot(drum, "driver", -DEPTH + 0.04, -DEPTH + 3.08, 4.12, 1.47, ROTOR)
    joints = root.find("equality")
    if joints is None:
        joints = add(root, "equality")
    for s in (-1, 1):
        # A true slider crank, closed by the physical pivot at each rod end.
        # Only internal pin joints, never a constraint on the hand or key.
        link = body(drum, f"rod{s}", (0.0, 0.0, 0.0))
        add(
            link,
            "joint",
            name=f"rod{s}/pivot",
            type="hinge",
            axis=(0, -1, 0),
            pos=np.array((s * PIN_X, DRIVE, s * PIN_Z)) * 0.001,
            armature=0.00000041,
            damping=0.000028,
        )
        inertia(link, 0.0029, (s * (PIN_X + SLIDE_X) * 0.5, DRIVE, s * PIN_Z / 2), (1.3, 6.7, 6.7))
        bolt = body(housing, f"bolt{s}", (0, 0, 0))
        add(
            bolt,
            "joint",
            name=f"bolt{s}/stroke",
            type="slide",
            axis=(-s, 0, 0),
            range=(-0.00042, 0.0112),
            stiffness=9.0,
            springref=0.013,
            armature=0.0003,
            damping=0.094,
            solreflimit=(0.001, 1.0),
        )
        inertia(bolt, 0.0145, (s * 108.0, DRIVE, 0.0), (3.0, 46.0, 46.0))
        a, b = sorted((s * 30.0, s * 184.1))
        brick(bolt, f"bolt{s}/steel", a, b, DRIVE - 1.52, DRIVE + 1.52, -4.0, 4.0, BOLT, IRON)
        add(
            joints,
            "connect",
            name=f"bolt{s}/pin",
            body1=f"rod{s}",
            body2=f"bolt{s}",
            anchor=np.array((s * SLIDE_X, DRIVE, 0.0)) * 0.001,
            solref=(0.001, 1.0),
            solimp=(0.998, 0.999, 0.00005),
        )


def key(w, scene):
    key = body(w, "key", scene.start, scene.heading, free=True)
    inertia(key, 0.0127, (0.0, 33.0, 0.0), (15.2, 7.73, 17.04))
    for j, (y, Y, width) in enumerate(bit_runs()):
        brick(
            key, "key/bit" + str(j), -width / 2, width / 2, y, Y, -THICK / 2, THICK / 2, PART, BRASS
        )
    # Model the ring itself, preserving the through-hole in the bow.
    for j in range(30):
        t = 2 * pi * j / 30
        r = (BOW_R + BOW_HOLE) / 2
        box(
            key,
            f"key/bow/{j}",
            (r * cos(t), BOW + r * sin(t), 0.0),
            (BOW_R - BOW_HOLE, 2 * r * np.tan(pi / 30), THICK),
            a=t,
            **contact(PART),
        ).set("rgba", BRASS)


class DoorKey:
    category = "door_key"
    seconds = 64.0
    instruction = (
        "拿起小柜钥匙，插入锁孔并转动，待两侧锁舌收回后把柜门拉开。",
        "Pick up the cupboard key, insert and turn it, then pull the door open.",
    )

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        self.angle = float(rng.uniform(1.31, 1.81))
        self.origin = np.r_[rng.uniform([448.0, -89.0], [496.0, 89.0]), 0.025]
        for _ in range(300):
            self.heading = float(rng.uniform(-pi, pi))
            self.start = np.r_[rng.uniform([324.0, -171.0], [452.0, 171.0]), THICK / 2 + 0.015]
            bow = self.start + yaw(self.heading) @ [0.0, BOW, 0.0]
            points = np.array([self.start, bow])
            local = (points - self.origin) @ yaw(self.angle)
            if (
                np.min(local[:, 1]) > 49.0
                and np.min(points[:, 0]) > 320.0
                and np.abs(points[:, 1]).max() < 175.0
                and np.linalg.norm(local[1, :2]) > 76.0
            ):
                break
        else:
            raise ValueError("no place for the loose cupboard key")
        self.layout = dict(
            version="foster-bachmann-v1",
            site="entry-floor",
            case_mm=self.origin.tolist(),
            case_yaw=self.angle,
            key_mm=self.start.tolist(),
            key_yaw=self.heading,
            lock_z_mm=AXIS,
        )
        self.picked = self.entered = self.seated = self.opened = self.forced = False
        self.dwell = 0.0

    def assemble(self, root):
        w = root.find("worldbody")
        box(w, "entry/floor", (0, 0, -24), (3900, 4100, 48), mu=0.78, ref=0.002)
        works(root, door(outer(w, self)))
        key(w, self)

    def bind(self, m, d, arms):
        self.bow = m.body("key").id
        self.door = m.body("door").id
        self.drum = m.body("drum").id
        self.tip = m.geom("key/bit0").id
        self.floor = m.geom("entry/floor").id
        self.jaws = [set(a.pads) for a in arms]
        self.pads = {p for a in arms for p in a.pads}
        self.angles = [
            m.joint(k).qposadr[0]
            for k in ("drum/rot", "door/swing", "bolt-1/stroke", "bolt1/stroke")
        ]

    def measure(self, m, d, elapsed):
        p, U = relative(d, "escutcheon", "key")
        drum, swing, left, right = d.qpos[self.angles]
        depth = 1.0 - p[1]
        miss = float(np.hypot(p[0], p[2]))
        tilt = degrees(np.arccos(np.clip(U[1, 1], -1.0, 1.0)))
        turn = (degrees(atan2(U[2, 0], U[0, 0])) + 90.0) % 180.0 - 90.0
        fingers = set()
        ground = driven = pull = False
        for pair, (i, j) in zip(d.contact.geom, m.geom_bodyid[d.contact.geom]):
            if self.bow in (i, j):
                fingers.add(i if j == self.bow else j)
                ground |= self.floor in pair
                driven |= self.drum in (i, j) and self.tip in pair
            pull |= self.door in (i, j) and (i in self.pads or j in self.pads)
        contact = any(len(p) >= 2 and p <= fingers for p in self.jaws)
        upright = d.body("carcase").xmat[8] > 0.945
        self.picked |= bool(contact and not ground and d.xpos[self.bow, 2] > 0.007)
        aligned = miss < 0.84 and tilt < 5.0
        self.entered |= bool(
            self.picked and contact and aligned and abs(turn) < 8.0 and 1.0 < depth < 19.0
        )
        self.seated |= bool(self.entered and aligned and abs(turn) < 10.0 and 25.0 < depth < 26.2)
        retracted = bool(min(left, right) > 0.00705)
        self.opened |= bool(
            self.seated
            and driven
            and contact
            and retracted
            and drum > 1.15
            and abs(turn) > 62.0
            and aligned
            and 24.66 < depth < 26.2
            and upright
        )
        self.forced |= bool(not upright or (swing > 0.034 and not self.opened))
        ok = (
            self.opened
            and not self.forced
            and swing > 0.128
            and (pull or (contact and aligned and depth > 23.0))
        )
        self.dwell = self.dwell + elapsed if ok else 0.0
        return dict(
            success=bool(self.dwell >= 0.12),
            lifted=self.picked,
            entered=self.entered,
            seated=self.seated,
            unlocked=self.opened,
            forced=self.forced,
            depth_mm=float(depth),
            axis_error_mm=miss,
            tilt_deg=float(tilt),
            cylinder_deg=degrees(drum),
            driving_contact=bool(driven),
            bolts_mm=[1000.0 * float(left), 1000.0 * float(right)],
            bolts_clear=retracted,
            swing_deg=degrees(swing),
            stable_s=self.dwell,
        )
