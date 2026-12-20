"""An opening, free-standing cupboard. Drawings in cabinet_assets/SOURCE.md.

X across the door, positive Y towards the person, Z up, drawing units mm.
Only contact with the supplied flat key drives the two moving bolts. The
panel and the cabinet are free to move. No action is applied to the key.
"""

from math import atan2, degrees, pi

import numpy as np

from .cabinet_drawing import AXIS, BOW, BOW_HOLE, BOW_R, DEPTH, DRIVE, PIN_X, PIN_Z, PLATES, SLIDE_X, THICK
from .parts import relative
from .roster import yaw

CASE, BOLT, ROTOR = 64, 128, 256
BRASS = ".59 .341 .113 1"
IRON = ".15 .166 .164 1"
WOOD = ".29 .172 .094 1"
YZ = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])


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
        from .components import assemble_parts
        assemble_parts(root, "door_key", {
            "carcase": (self.origin, self.angle),
            "key": (self.start, self.heading),
        })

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
