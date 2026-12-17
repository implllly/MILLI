"""Turn the supplied key in a spring-latched household keepsake box.

CAD frame: +Y faces the user, insertion along -Y, Z up. Dimensions in mm.
Only the key and lid can perform the release. No motor drives either latch.
"""

import math

import numpy as np
from scipy.spatial.transform import Rotation

from .parts import add, body, box, cylinder, inertia, relative, table
from .roster import DETAIL, FIXED, HANDS, PART, yaw

HOOK, LID = 64, 128
FACE, AXIS, BEAM = 45.6575, 43.0, 40.49475
HINGE = (0.0, -50.19, 63.097)
FLAT = 59.97968
WOOD, BRASS, IRON = ".22 .099 .041 1", ".63 .44 .16 1", ".16 .15 .15 1"


def _material(role):
    mask = HANDS | FIXED
    if role == PART:
        mask |= DETAIL | HOOK | LID
    elif role == HOOK:
        mask |= PART | LID
    elif role == LID:
        mask |= HOOK | PART
    else:
        mask |= PART
    return dict(
        category=role,
        mask=mask,
        ref=0.0013,
        mu=0.49 if role == PART else 0.34,
        condim=4,
        spin=0.00014,
        roll=0.00001,
    )


def _block(node, name, x0, x1, y0, y1, z0, z1, role=DETAIL):
    box(
        node,
        name,
        [(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2],
        [x1 - x0, y1 - y0, z1 - z0],
        **_material(role),
    ).set("rgba", WOOD if role == DETAIL else IRON)


def _section(root, parent, name, profile, near, far, role):
    """One convex part of a printed section in its actual CAD coordinates."""
    asset = root.find("asset")
    if asset is None:
        asset = add(root, "asset")
    pts = np.array([[x, y, z] for y in (near, far) for x, z in profile])
    add(asset, "mesh", name=name, vertex=pts.ravel() * 0.001)
    k = _material(role)
    add(
        parent,
        "geom",
        name=name,
        mesh=name,
        type="mesh",
        group=3,
        mass=0,
        contype=role,
        conaffinity=k["mask"],
        friction=(0.18, k["spin"], k["roll"]),
        solref=(k["ref"], 1.0),
        solimp=(0.972, 0.999, 0.000065),
        condim=4,
        rgba=IRON,
    )


def _case(root, chest):
    # Four walls, bottom and two walls of the lock pocket. The key slot is
    # open all the way through the front. A smaller rear bearing takes the tip.
    _block(chest, "box/floor", -75.0, 75.0, -43.0, 43.0, 0.0, 4.8)
    _block(chest, "box/back", -75.0, 75.0, -43.0, -39.0, 4.8, FLAT)
    for side in (-1, 1):
        l, r = sorted((side * 70.6, side * 75.0))
        _block(chest, f"box/wall/{side}", l, r, -39.0, 42.0, 4.8, FLAT)
        l, r = sorted((side * 2.7, side * 71.0))
        _block(chest, f"box/front/{side}", l, r, 39.5, 43.0, 4.8, FLAT - 28.0)
        l, r = sorted((side * 11.0, side * 71.0))
        _block(chest, f"box/front-top/{side}", l, r, 39.5, 43.0, 31.0, FLAT)
    for i, (y0, y1, w, bottom) in enumerate(
        ((43.235, FACE, 2.4, 34.6), (35.332, 37.755, 0.0, 40.3))
    ):
        for side in (-1, 1):
            l, r = sorted((side * 2.7, side * 11.0))
            _block(chest, f"box/plate/{i}/{side}", l, r, y0, y1, 4.8, FLAT)
            if w:
                l, r = sorted((side * w, side * 2.7))
                _block(chest, f"box/ward/{side}", l, r, y0, y1, bottom, 41.76)
        _block(chest, f"box/lower/{i}", -2.7, 2.7, y0, y1, 4.8, bottom)
        _block(chest, f"box/crown/{i}", -2.7, 2.7, y0, y1, 45.7, FLAT)
        for j in range(24):
            t = 2 * math.pi * (j + 0.5) / 24
            if i == 0 and math.sin(t) < -0.45:
                continue
            R = Rotation.from_euler("y", -t).as_matrix()
            p = [3.32 * math.cos(t), (y0 + y1) / 2, AXIS + 3.32 * math.sin(t)]
            box(chest, f"box/bore/{i}/{j}", p, (1.24, y1 - y0, 0.84), Q=R, **_material(DETAIL)).set(
                "rgba", IRON
            )

    # The lower latch is a cantilever. Represent its compliance by one flexure
    # at its root. The upper hook is integral to the moving cover.
    leaf = body(chest, "box/leaf", (0, 0, 0))
    add(
        leaf,
        "joint",
        type="hinge",
        name="box/flex",
        pos=(-0.00713, 0.040495, 0.01954),
        axis=(0, 1, 0),
        range=(-0.25, 0.017),
        stiffness=0.10,
        damping=0.0011,
        armature=0.0000006,
        solreflimit=(0.001, 1.0),
    )
    inertia(leaf, 0.0016, (-6.0, BEAM, 40.0), (11.3, 11.5, 2.5))
    lo, hi = BEAM - 2.34, BEAM + 2.34
    _block(leaf, "box/shank", -9.432, -4.832, lo, hi, 19.54, 59.98, HOOK)
    _section(
        root,
        leaf,
        "box/heel",
        [(-4.832, 44.097), (-2.232, 46.697), (-2.232, 49.912), (-3.432, 51.113), (-4.832, 51.113)],
        lo,
        hi,
        HOOK,
    )
    _section(
        root,
        leaf,
        "box/barb",
        [(-4.832, 50.98), (-3.432, 51.113), (-3.432, 56.38), (-4.832, 59.98)],
        lo,
        hi,
        HOOK,
    )
    _section(
        root,
        leaf,
        "box/return",
        [
            (-4.832, 56.60),
            (0.143, 55.81),
            (0.143, 57.20),
            (-2.66, 59.737),
            (-3.34, 59.98),
            (-4.832, 59.98),
        ],
        lo,
        hi,
        HOOK,
    )
    lid = body(chest, "box/lid", (0, 0, 0))
    add(
        lid,
        "joint",
        type="hinge",
        name="box/hinge",
        axis=(1, 0, 0),
        pos=np.array(HINGE) * 0.001,
        range=(0.0, 1.99),
        damping=0.004,
        frictionloss=0.001,
        solreflimit=(0.001, 1.0),
    )
    inertia(lid, 0.109, (0.0, -1.7, 79.5), (35.0, 48.0, 54.0))
    _block(lid, "box/rim", -75.0, 75.0, -43.1, 45.2, 62.0, 73.0, LID)
    # Leave the latch pocket open. Filling the underside of this recess jams
    # the cantilever against the lid even when the key is turned fully.
    _block(lid, "box/rim-back", -75.0, 75.0, -43.1, 37.6, FLAT, 62.0, LID)
    _block(lid, "box/rim-left", -75.0, -21.0, 37.6, 45.2, FLAT, 62.0, LID)
    _block(lid, "box/rim-right", 10.0, 75.0, 37.6, 45.2, FLAT, 62.0, LID)
    for j in range(12):
        y = (j - 5.5) * 7.1
        h = 73.0 + 42.48 * math.sqrt(1.0 - (y / 43.0) ** 2)
        _block(lid, f"box/dome/{j}", -75.0, 75.0, y - 3.55, y + 3.55, 73.0, h, LID)
    _section(
        root,
        lid,
        "box/catch",
        [(0.154, 55.6), (0.401, 51.78), (6.599, 51.78), (8.0, 53.18), (8.0, 60.0), (0.154, 60.0)],
        lo,
        hi,
        LID,
    )
    _section(
        root,
        lid,
        "box/toe",
        [(-3.421, 54.898), (-0.282, 52.022), (0.401, 51.78), (0.401, 55.55), (-3.421, 56.225)],
        lo,
        hi,
        LID,
    )


def _key(w, scene):
    k = body(w, "bow", scene.start, scene.key_yaw, free=True)
    inertia(k, 0.0054, (0.0, 34.0, 0.6), (13.6, 7.8, 15.6))
    # Inscribed cylinder approximation to the flats, with a single offset bit.
    cylinder(
        k,
        "bow/stem",
        (0.0, 10.0, 0.0),
        2.448,
        20.0,
        Q=Rotation.from_euler("x", np.pi / 2).as_matrix(),
        **_material(PART),
    ).set("rgba", BRASS)
    box(k, "bow/bit", (-4.99, 4.963, 0.0), (6.42, 4.68, 3.6), **_material(PART)).set("rgba", BRASS)
    box(k, "bow/collar", (0.0, 22.12, 0.724), (10.9, 4.38, 5.048), **_material(PART)).set(
        "rgba", BRASS
    )
    # A small through-hole for the key ring is visible in the CAD.
    cylinder(k, "bow/ring", (0.0, 38.468, 0.724), 16.0, 5.048, **_material(PART)).set("rgba", BRASS)


class Lockbox:
    category = "lockbox"
    seconds = 60.0
    instruction = (
        "拿起收纳箱钥匙，插入锁孔并转动，保持解锁并掀起箱盖。",
        "Pick up the matching key, insert and turn it, then open the lid while unlocked.",
    )

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        self.center = np.r_[rng.uniform([436.0, -126.0], [502.0, 132.0]), 0.02]
        self.angle = rng.uniform(0.81, 2.32)
        for _ in range(320):
            self.key_yaw = rng.uniform(-np.pi, np.pi)
            self.start = np.r_[rng.uniform([323.0, -173.0], [462.0, 173.0]), 2.48]
            bow = self.start + yaw(self.key_yaw) @ [0.0, 38.468, 0.0]
            axis = np.vstack((self.start, bow))
            q = (axis - self.center) @ yaw(self.angle)
            if (
                np.min(q[:, 1]) > 77.0
                and np.max(q[:, 1]) < 242.0
                and np.abs(q[:, 0]).max() < 241.0
                and np.min(axis[:, 0]) > 322.0
                and np.abs(axis[:, 1]).max() < 181.0
            ):
                break
        else:
            raise ValueError("cannot place key on desktop")
        self.layout = dict(
            version="drlex-200-v1",
            box_mm=self.center.tolist(),
            yaw_rad=self.angle,
            key_mm=self.start.tolist(),
            key_yaw_rad=self.key_yaw,
        )
        self.picked = self.approached = self.inserted = self.unlocked = self.bypass = False
        self.held = 0.0

    def assemble(self, root):
        w = root.find("worldbody")
        table(w)
        chest = body(w, "box", self.center, self.angle, free=True)
        inertia(chest, 0.174, (0.0, 1.0, 24.0), (36.0, 55.0, 58.0))
        _case(root, chest)
        _key(w, self)

    def bind(self, m, d, arms):
        self.key = m.body("bow").id
        self.latch = m.body("box/leaf").id
        self.cover = m.body("box/lid").id
        self.bit = m.geom("bow/bit").id
        self.floor = m.geom("desk/top").id
        self.pads = {i for a in arms for i in a.pads}
        self.joints = [m.joint("box/" + s).qposadr[0] for s in ("flex", "hinge")]

    def measure(self, m, d, elapsed):
        p, R = relative(d, "box", "bow")
        flex, lid = d.qpos[self.joints]
        depth = FACE - p[1]
        error = float(np.hypot(p[0], p[2] - AXIS))
        tilt = math.degrees(math.acos(np.clip(R[1, 1], -1.0, 1.0)))
        turn = math.degrees(math.atan2(R[0, 0], R[2, 0]))
        held = resting = push = pick_lid = False
        for pair, (a, b) in zip(d.contact.geom, m.geom_bodyid[d.contact.geom]):
            if self.key in (a, b):
                held |= a in self.pads or b in self.pads
                resting |= self.floor in pair
                push |= self.bit in pair and self.latch in (a, b)
            if self.cover in (a, b):
                pick_lid |= a in self.pads or b in self.pads
        upright = d.body("box").xmat[8] > 0.91
        self.picked |= bool(held and not resting and d.xpos[self.key, 2] > 0.009)
        aligned = tilt < 9.0 and error < 1.0
        self.approached |= bool(self.picked and aligned and 0.5 < depth < 7.0 and abs(turn) < 12.0)
        self.inserted |= bool(
            self.approached and aligned and 9.35 < depth < 10.9 and abs(turn) < 11.0
        )
        released = bool(
            self.inserted
            and 9.25 < depth < 11.0
            and aligned
            and held
            and 38.0 < turn < 119.0
            and push
            and flex < -0.098
            and upright
        )
        self.unlocked |= released
        self.bypass |= bool(lid > 0.082 and not self.unlocked)
        valid = bool(self.unlocked and not self.bypass and upright and lid > 0.29 and pick_lid)
        self.held = self.held + elapsed if valid else 0.0
        return dict(
            success=bool(self.held > 0.12),
            picked=self.picked,
            inserted=self.inserted,
            turn_deg=turn,
            key_error_mm=error,
            depth_mm=float(depth),
            tilt_deg=tilt,
            tooth_contact=bool(push),
            latch_deg=float(-math.degrees(flex)),
            released=released,
            unlocked=self.unlocked,
            bypass=self.bypass,
            lid_deg=math.degrees(lid),
            lid_held=bool(pick_lid),
            stable_s=self.held,
        )
