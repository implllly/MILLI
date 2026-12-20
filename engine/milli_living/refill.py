"""Loose BIC-format refill, front insertion into a free triangular barrel.

The two variants cover insertion and full exchange in a non-retractable
pen. See refill_assets/SOURCE.md for dimensions and limitations.
"""

import math

import numpy as np

from .finger_contact import finger_bodies
from .parts import relative
from .roster import PART, yaw

# Cameron187's CustomizableTriangularPen.scad in millimetres.
SIDE, LENGTH, FIT = 12.0, 100.0, 0.7
SHAFT, SOCKET = 121.0, 10.0
TUBE_R, COLLAR_R = 1.5, 2.0
HALF = (SHAFT + SOCKET) / 2
# Exposed writing point, outside the tube / barrel mating length.
NIB = 6.0
FRONT = LENGTH / 2
R = SIDE / math.sqrt(12.0)
AXIS_X = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])


class Refill:
    category = "refill"
    exchange = False
    seconds = 50.0
    instruction = (
        "将笔芯细管从蓝色笔杆的锥形开口穿入，直到黑色粗端入座，松手。",
        "Insert the tube through the tapered opening of the blue barrel. "
        "Seat the black collar and release the pen.",
    )

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        xy = rng.uniform((384, -165), (518, 165), (2, 2))
        while np.linalg.norm(xy[1] - xy[0]) < FRONT + HALF + 12:
            xy[1] = rng.uniform((384, -165), (518, 165))
        self.layout = dict(
            version="triangular-bic-2",
            xy_mm=xy.tolist(),
            yaw_rad=rng.uniform(-math.pi, math.pi, 2).tolist(),
            tolerance_diameter_mm=FIT,
            design="thingiverse:1460520",
        )
        self.picked = self.started = self.fed = False
        self.stable = 0.0

    def assemble(self, root):
        from .components import assemble_parts
        angle = self.layout["yaw_rad"][0]
        poses = {
            "barrel": ((*self.layout["xy_mm"][0], R + .018), angle),
            "cartridge": ((*self.layout["xy_mm"][1], COLLAR_R + .018), self.layout["yaw_rad"][1]),
        }
        if self.exchange:
            start = np.array(poses["barrel"][0]) + yaw(angle) @ [FRONT - HALF, 0., 0.]
            poses["spent"] = (start, angle)
        assemble_parts(root, "change_refill" if self.exchange else "refill", poses)
        if self.exchange:
            # New and spent refills must also collide with one another.
            for g in root.findall("worldbody/body[@name='cartridge']/geom"):
                g.set("conaffinity", str(int(g.get("conaffinity")) | PART))

    def bind(self, m, d, arms):
        self.finger_bodies = finger_bodies(m, arms)
        self.ids = {m.body(k).id for k in ("barrel", "cartridge")}
        self.cartridge = m.body("cartridge").id
        self.pads = [set(a.pads) for a in arms]
        self.v = [int(m.joint(k + "/free").dofadr[0]) for k in ("barrel", "cartridge")]

    def on_contact(self, m, d):
        # A short traversal of the guide still counts. Release and settling
        # are measured only on the normal actuator clock.
        if not self.fed:
            self._track_feed(m, d)

    def _track_feed(self, m, d):
        other, grip = set(), set()
        for a, b in m.geom_bodyid[d.contact.geom]:
            if a in self.ids:
                other.add(b)
            if b in self.ids:
                other.add(a)
            if a == self.cartridge:
                grip.add(b)
            if b == self.cartridge:
                grip.add(a)
        self.picked |= any(hand <= grip for hand in self.pads)
        p, Q = relative(d, "barrel", "cartridge")
        axis = Q[:, 0]
        tail, front = p - HALF * axis, p + HALF * axis
        axial = FRONT - float(tail[0])
        tilt = math.degrees(math.acos(float(np.clip(axis[0], -1.0, 1.0))))
        near = float(np.linalg.norm(tail[1:]))
        # Check the shaft's line at BOTH ends of the engaged region. The
        # emerging tail may overhang the rear end of the barrel at full depth.
        # A sideways or backward refill on the desk has no insertion depth.
        # Never extrapolate the line to a distant plane outside the cartridge.
        skew, depth = near, 0.0
        if axis[0] > 0.85 and tail[0] <= FRONT and front[0] >= FRONT - 0.6:

            def radial(x):
                return float(np.linalg.norm(tail[1:] + (x - tail[0]) * axis[1:] / axis[0]))

            skew = max(radial(min(FRONT, front[0])), radial(max(-FRONT, tail[0])))
            if skew < 1.35:
                depth = axial
        if depth <= 0.0:
            self.started = self.fed = False
        if self.picked and 0.0 < depth < SOCKET and near < 0.95 and tilt < 20:
            self.started = True
        if self.started and 35.0 < depth < LENGTH and skew < 0.62 and tilt < 2.0:
            self.fed = True
        return other, depth, front, skew, tilt

    def measure(self, m, d, elapsed):
        other, depth, front, skew, tilt = self._track_feed(m, d)
        release = self.finger_bodies.isdisjoint(other)
        still = all(
            np.linalg.norm(d.qvel[i : i + 3]) < 0.005
            and np.linalg.norm(d.qvel[i + 3 : i + 6]) < 0.2
            for i in self.v
        )
        seated = (
            depth > LENGTH and abs(float(front[0]) - FRONT) < 0.45 and skew < 0.43 and tilt < 0.52
        )
        self.stable = self.stable + elapsed if self.fed and seated and release and still else 0.0
        return dict(
            success=self.stable >= 0.18,
            gripped=self.picked,
            entered=self.started,
            fed=self.fed,
            seated=bool(seated),
            released=release,
            insertion_mm=depth,
            tilt_deg=tilt,
            radial_mm=skew,
            stable_s=self.stable,
        )


class ChangeRefill(Refill):
    """Replace the installed stick. A bare barrel or reseated spent stick fails."""

    exchange = True
    seconds = 75.0
    instruction = (
        "取出蓝色笔杆中的旧芯，放回桌面一旁。换入有墨的新芯，推到位后松手。",
        "Remove the spent refill and put it aside on the desk. Insert the full "
        "refill through the tapered opening, seat the collar and release.",
    )

    def __init__(self, seed):
        super().__init__(seed)
        self.layout["version"] = "triangular-bic-swap-1"
        # A seated tube overhangs the rear of the barrel. Test the entire
        # exposed length against the loose refill, including its nib.
        a, b = self.layout["yaw_rad"]
        rear = (
            np.asarray(self.layout["xy_mm"][0])
            - np.linspace(FRONT, 2 * HALF - FRONT, 17)[:, None] * yaw(a)[:2, 0]
        )
        rng = np.random.default_rng(np.random.SeedSequence([self.seed, 1]))
        while True:
            new = np.asarray(self.layout["xy_mm"][1])
            delta = rear - new
            axial = delta @ yaw(b)[:2, 0]
            closest = new + np.clip(axial, -HALF, HALF + NIB)[:, None] * yaw(b)[:2, 0]
            if np.linalg.norm(rear - closest, axis=1).min() >= 12.0:
                break
            new = rng.uniform((384, -165), (518, 165))
            while np.linalg.norm(new - self.layout["xy_mm"][0]) < FRONT + HALF + 12:
                new = rng.uniform((384, -165), (518, 165))
            self.layout["xy_mm"][1] = new.tolist()
        self.taken = self.extracted = self.parked = False
        self.rest = 0.0

    def bind(self, m, d, arms):
        super().bind(m, d, arms)
        self.old = m.body("spent").id
        self.floor = m.geom("desk/top").id
        self.old_dof = int(m.joint("spent/free").dofadr[0])

    def measure(self, m, d, elapsed):
        contacts = d.contact.geom
        ids = m.geom_bodyid[contacts]
        others = set(ids[:, 1][ids[:, 0] == self.old]) | set(ids[:, 0][ids[:, 1] == self.old])
        on_desk = bool(
            np.any(contacts[ids[:, 0] == self.old, 1] == self.floor)
            or np.any(contacts[ids[:, 1] == self.old, 0] == self.floor)
        )
        grip = any(hand <= others for hand in self.pads)
        released = self.finger_bodies.isdisjoint(others)
        p, Q = relative(d, "barrel", "spent")
        tail = p - HALF * Q[:, 0]
        # A pinch while pulling the shaft along the bore must precede
        # complete withdrawal through the writing end.
        if (
            grip
            and -FRONT < tail[0] < FRONT - 5.0
            and np.linalg.norm(tail[1:]) < 1.0
            and Q[0, 0] > 0.99
        ):
            self.taken = True
        if (
            self.taken
            and tail[0] > FRONT + 2.0
            and Q[0, 0] > 0.98
            and np.linalg.norm(tail[1:]) < 10.0
        ):
            self.extracted = True
        v = d.qvel[self.old_dof : self.old_dof + 6]
        still = np.linalg.norm(v[:3]) < 0.005 and np.linalg.norm(v[3:]) < 0.2
        aside = (
            on_desk and released and not self.ids.intersection(others) and np.linalg.norm(p) > 85.0
        )
        self.rest = self.rest + elapsed if self.extracted and aside and still else 0.0
        self.parked |= self.rest >= 0.12
        # The new shaft may enter while the spent one settles. Both
        # independent dwell intervals must still be current at acceptance.
        result = super().measure(m, d, elapsed)
        result.update(
            spent_gripped=self.taken,
            withdrawn=self.extracted,
            put_aside=self.parked,
            spent_on_desk=on_desk,
            spent_stable_s=self.rest,
            spent_tail_x_mm=float(tail[0]),
            spent_tail_radial_mm=float(np.linalg.norm(tail[1:])),
        )
        result["success"] = result["success"] and self.rest >= 0.12
        return result
