"""Free empty 500 mL bottle with a PCO 1881 closure. See bottle_assets."""

import math

import numpy as np

from .finger_contact import finger_bodies
from .parts import azimuth, body, box, cylinder, inertia, offset, relative, table, wrap
from .roster import DETAIL, FIXED, HANDS, PART, yaw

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


def _color(g, rgba):
    g.set("rgba", rgba)


def _helix(b, inner, opts):
    """Overlapping, inclined convex facets, with space between adjacent turns.

    The axial thickness is a rectangular approximation to rounded flanks
    at the working radius. Each contact normal has a tangential component.
    The cap rib runs halfway between two successive neck crests.
    """
    lo, hi = (CAP_TIP, BORE) if inner else (ROOT, CREST)
    r = (lo + hi) / 2
    slope = math.atan(PITCH / (2 * math.pi * r))
    c, s = math.cos(slope), math.sin(slope)
    tilt = np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    # Split exactly at vents rather than dropping whole coarse facets.
    cuts = [0.0, SWEEP]
    if not inner:
        for turn in (0.0, 360.0):
            for a in VENTS:
                for sign in (-1, 1):
                    edge = turn + a + sign * VENT_HALF
                    if 0 < edge < SWEEP:
                        cuts.append(edge)
    cuts.sort()
    index = 0
    for t0, t1 in zip(cuts, cuts[1:]):
        if not inner and any(abs(wrap((t0 + t1) / 2 - a)) < VENT_HALF for a in VENTS):
            continue
        n = math.ceil((t1 - t0) / 10.0)
        arc = (t1 - t0) / n
        for i in range(n):
            turn = t0 + arc * (i + 0.5)
            angle = -turn
            dep = 1.70 + PITCH * (turn / 360.0 + (0.5 if inner else 0.0))
            # End tapers reduce radial overlap near both thread starts.
            factor = min(turn / 15.0, (SWEEP - turn) / 15.0, 1.0)
            depth = (hi - lo) * factor
            mid = hi - depth / 2 if inner else lo + depth / 2
            span = 2 * mid * math.tan(math.radians(arc / 2))
            name = ("cap" if inner else "bottle") + f"/thread/{index}"
            g = box(
                b,
                name,
                offset((0.0, 0.0, -dep), mid, angle),
                (depth, span, 0.94 if inner else 1.32),
                Q=yaw(math.radians(angle)) @ tilt,
                **opts,
            )
            _color(g, BLUE if inner else TEAL)
            index += 1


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
        world = root.find("worldbody")
        table(world)
        lay = self.layout
        b = body(world, "bottle", lay["bottle_mm"], lay["bottle_yaw"], free=True)
        cap = body(world, "cap", lay["cap_mm"], lay["cap_yaw"], free=True)
        # Empty PET shell. No ballast, prescribed upright pose or desk weld.
        inertia(b, 0.022, (0.0, 0.0, -106.0), (62.0, 62.0, 28.4))
        inertia(cap, 0.0044, (0.0, 0.0, -2.3), (9.7, 9.7, 12.8))
        base = dict(category=PART, mask=FIXED | DETAIL | HANDS, mu=0.22, condim=3)
        cover = dict(category=DETAIL, mask=FIXED | PART | HANDS, mu=0.22, condim=3)
        # Each of the five lobes bears on the real tabletop.
        for i in range(5):
            center = offset((0.0, 0.0, -MOUTH + 4.7), 17.875, i * 72.0)
            _color(cylinder(b, f"bottle/heel{i}", center, 4.86, 9.4, **base), PET)
        for name, radius, z0, z1, shade in (
            ("bottom", 30.9, -MOUTH + 7.8, -MOUTH + 16.25, PET),
            ("body", 32.5, -MOUTH + 16.25, -MOUTH + 50.5, PET),
            ("label", 32.15, -MOUTH + 50.5, -MOUTH + 111.5, PET),
            ("band", 32.5, -MOUTH + 111.5, -MOUTH + 114.0, PET),
            ("groove1", 31.1, -MOUTH + 114.0, -MOUTH + 118.0, PET),
            ("rib", 32.5, -MOUTH + 118.0, -MOUTH + 120.0, PET),
            ("groove2", 31.1, -MOUTH + 120.0, -MOUTH + 124.0, PET),
            ("shoulder", 32.5, -MOUTH + 124.0, -MOUTH + 133.0, PET),
            ("taper", 30.74, -MOUTH + 133.0, -MOUTH + 140.0, PET),
            ("taper-mid", 27.5, -MOUTH + 140.0, -MOUTH + 149.0, PET),
            ("taper-side", 22.5, -MOUTH + 149.0, -MOUTH + 157.0, PET),
            ("taper-end", 17.5, -MOUTH + 157.0, -MOUTH + 165.5, PET),
            ("flare", 14.0, -MOUTH + 165.5, -MOUTH + 174.0, PET),
            ("neck", 12.5, -MOUTH + 174.0, -17.0, PET),
            ("ring", 16.5, -17.0, -15.39, TEAL),
            ("recess", 12.25, -15.39, -11.2, PET),
            ("bead", 14.0, -11.2, -9.8, TEAL),
        ):
            g = cylinder(b, "bottle/" + name, (0.0, 0.0, (z0 + z1) / 2), radius, z1 - z0, **base)
            _color(g, shade)
        # Preserve the open lip. The small interior draft is neglected.
        inner = 21.74 / 2
        for name, radius, z0, z1, shade in (
            ("root", ROOT, -9.8, -1.7, PET),
            ("rim", 25.07 / 2, -1.7, 0.0, TEAL),
        ):
            mid = (inner + radius) / 2
            for i in range(32):
                a = i * 360.0 / 32.0
                g = box(
                    b,
                    f"bottle/{name}/{i}",
                    offset((0.0, 0.0, (z0 + z1) / 2), mid, a),
                    (radius - inner, 2 * mid * math.tan(math.pi / 32), z1 - z0),
                    a=math.radians(a),
                    **base,
                )
                _color(g, shade)
        _color(cylinder(cap, "cap/ceiling", (0.0, 0.0, WALL / 2), CAP_R, WALL, **cover), BLUE)
        mid = (BORE + CAP_R) / 2.0
        for i in range(32):
            a = i * 360.0 / 32.0
            g = box(
                cap,
                f"cap/skirt/{i}",
                offset((0.0, 0.0, -SKIRT / 2), mid, a),
                (WALL, 2 * mid * math.tan(math.pi / 32), SKIRT),
                a=math.radians(a),
                **cover,
            )
            _color(g, BLUE)
        _helix(b, False, base)
        _helix(cap, True, cover)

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
