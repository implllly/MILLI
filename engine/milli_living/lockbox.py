"""Turn the supplied key in a spring-latched household keepsake box.

CAD frame: +Y faces the user, insertion along -Y, Z up. Dimensions in mm.
Only the key and lid can perform the release. No motor drives either latch.
"""

import math

import numpy as np

from .parts import relative
from .roster import yaw

HOOK, LID = 64, 128
FACE, AXIS, BEAM = 45.6575, 43.0, 40.49475
HINGE = (0.0, -50.19, 63.097)
FLAT = 59.97968
WOOD, BRASS, IRON = ".22 .099 .041 1", ".63 .44 .16 1", ".16 .15 .15 1"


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
        from .components import assemble_parts
        assemble_parts(root, "lockbox", {
            "box": (self.center, self.angle),
            "bow": (self.start, self.key_yaw),
        })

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
