"""Free empty 500 mL bottle with a PCO 1881 closure. See bottle_assets."""

import math

import numpy as np

from .finger_contact import finger_bodies
from .parts import azimuth, relative, wrap

# BOSL2 bottlecaps.scad, _bc_pco_dimensions, _bc_pet_specs,
# _bc_cap_entry_radius, _bc_standard_cap_profile. See bottle_assets/LICENSE.
PITCH = 2.70
ROOT = 24.20 / 2
CREST = 27.40 / 2
BORE = CREST + 0.10
CAP_R = BORE + 2.0
CAP_TIP = 25.07 / 2 + 0.10
WALL = 2.0
SKIRT = 9.40
MOUTH = 205.0 - WALL
SWEEP = 650.0
VENTS = (62.0, 118.0, 242.0, 298.0)
VENT_HALF = math.degrees(math.asin(1.82 / (2 * ROOT)))
TEAL = ".13 .57 .56 1"
PET = ".44 .73 .77 1"
BLUE = ".06 .25 .61 1"
INK = ".07 .13 .24 1"


def clear_home(xy):
    """Conservative bounds of the fingers at bottle-shoulder height (mm).

    Use the union on every platform, so a seed always names the same layout.
    The single Piper inner pad reaches y=-126 and the dual pair reaches
    |y|=169. Allow 32.5 mm for the widest section, plus 3.5 mm clearance.
    """
    x, y = xy
    for left, right, low, high in (
        (350.0, 382.0, -196.0, -125.0),
        (355.0, 387.0, -237.0, -168.0),
        (355.0, 387.0, 168.0, 237.0),
    ):
        if math.hypot(max(0.0, left - x, x - right), max(0.0, low - y, y - high)) < 36.0:
            return False
    return True


class Bottle:
    category = "bottle"
    instruction = (
        "拿起散放的蓝盖，旋紧在容器的开口端，松开双手。",
        "Pick up the loose blue cap, screw it onto the open neck and release both parts.",
    )
    seconds = 40.0

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        # Both positions are independent. Never elevate the mouth or the cap
        # on a stand. A small initial separation lets gravity settle the parts.
        points = rng.uniform((337.0, -157.0), (493.0, 157.0), (2, 2))
        # At z=203 mm the far edge of the Tianji head image is much
        # closer than it is at the table. Keep the rim inside it on retries.
        while True:
            points[0] = rng.uniform((316.0, -137.0), (374.0, 137.0))
            if clear_home(points[0]):
                break
        while abs(points[1, 1] - points[0, 1]) < 81.0:
            points[1] = rng.uniform((337.0, -157.0), (493.0, 157.0))
        a, b = rng.uniform(-math.pi, math.pi, 2)
        self.layout = dict(
            version="pet500-pco1881-v3",
            bottle_mm=[*points[0].tolist(), MOUTH + 0.025],
            cap_mm=[*points[1].tolist(), SKIRT + 0.025],
            bottle_yaw=float(a),
            cap_yaw=float(b),
            pitch_mm=PITCH,
            design="65 x 205 mm PET / BOSL2 PCO1881",
        )
        self.lifted = self.engaged = False
        self.start = None
        self.last = self.rotation = self.dwell = 0.0

    def assemble(self, root):
        from .components import assemble_parts
        assemble_parts(root, "bottle", {
            "bottle": (self.layout["bottle_mm"], self.layout["bottle_yaw"]),
            "cap": (self.layout["cap_mm"], self.layout["cap_yaw"]),
        })

    def bind(self, m, d, arms):
        self.finger_bodies = finger_bodies(m, arms)
        self.hands = [set(a.pads) for a in arms]
        self.tcp = [a.tcp for a in arms]
        self.bottle, self.cap = (m.body(k).id for k in ("bottle", "cap"))
        self.vel = [int(m.joint(k + "/free").dofadr[0]) for k in ("bottle", "cap")]
        self.threads = np.array(["/thread/" in (m.geom(i).name or "") for i in range(m.ngeom)])

    def measure(self, m, d, elapsed):
        p, Q = relative(d, "bottle", "cap")
        yaw_deg = azimuth(Q)
        gap = float(p[2])
        radial = float(np.linalg.norm(p[:2]))
        tilt = math.degrees(math.acos(np.clip(Q[2, 2], -1.0, 1.0)))
        touched, held = set(), set()
        thread = False
        for i, j in d.contact.geom:
            a, b = m.geom_bodyid[[i, j]]
            if a == self.cap:
                touched.add(int(b))
            if b == self.cap:
                touched.add(int(a))
            if a == self.bottle:
                held.add(int(b))
            if b == self.bottle:
                held.add(int(a))
            thread |= bool(self.threads[i] and self.threads[j])
        grip = any(hand <= touched for hand in self.hands)
        if grip and d.xpos[self.cap, 2] > (SKIRT + 3.0) / 1000:
            self.lifted = True
        self._track(gap, radial, tilt, yaw_deg, thread)
        clear = self.finger_bodies.isdisjoint(touched | held)
        clear &= all(
            min(np.linalg.norm(d.site_xpos[t] - d.xpos[i]) for i in (self.bottle, self.cap)) > 0.062
            for t in self.tcp
        )
        still = all(
            np.linalg.norm(d.qvel[k : k + 3]) < 0.003
            and np.linalg.norm(d.qvel[k + 3 : k + 6]) < 0.12
            for k in self.vel
        )
        upright = d.xmat[self.bottle, 8] > 0.996
        seated = (
            self.engaged
            and self.rotation >= 450
            and -0.08 <= gap < 0.14
            and radial < 0.18
            and tilt < 0.95
        )
        self.dwell = self.dwell + elapsed if seated and clear and still and upright else 0.0
        return dict(
            success=bool(self.dwell >= 0.2),
            lifted=self.lifted,
            thread_contact=thread,
            engaged=self.engaged,
            clockwise_deg=self.rotation,
            gap_mm=gap,
            lateral_mm=radial,
            tilt_deg=tilt,
            released=bool(clear),
            seated=bool(seated),
            stable_s=self.dwell,
        )

    def _track(self, gap, radial, tilt, angle, contact):
        # Pure observer. Reject jumps between helix turns, independent spinning
        # or pressing straight down. Regrasp is allowed without losing progress.
        phase = abs(wrap(angle - gap * 360 / PITCH)) * PITCH / 360
        if not self.lifted or radial > 0.55 or tilt > 4.0 or not -0.1 <= gap < 8.8 or phase > 0.48:
            self.start = None
            self.rotation = 0.0
            self.engaged = False
        elif self.start is None:
            if contact and gap > 3.65:
                self.start = gap
                self.engaged = True
        else:
            self.rotation += wrap(self.last - angle)
            if abs((self.start - gap) - self.rotation * PITCH / 360.0) > 0.84:
                self.start = None
                self.rotation = 0.0
                self.engaged = False
        self.last = angle
