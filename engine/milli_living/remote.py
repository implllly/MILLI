"""Free handheld IR remote with the back open. See remote_assets/SOURCE.md.

Free 2xAA pack and two interchangeable loose cells. Internal compression is
a single spring coordinate per bay. No snap, placement force or fixture.
"""

import math

import numpy as np

from .finger_contact import finger_bodies
from .parts import add, body, box, cylinder, inertia, relative, table
from .remote_keys import KEYS, REST
from .roster import DETAIL, FIXED, HANDS, PART

LENGTH, WIDTH = 59.51, 32.92
AXIS = np.array(((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0)))
DARK = ".037 .043 .048 1"
METAL = ".54 .55 .57 1"
CASE = dict(category=DETAIL, mask=PART | FIXED | HANDS, mu=0.44)
# Keep axial rolling passive. The sixth contact dimension activates a
# small rolling resistance instead of letting a tiny initial roll persist.
CELL = dict(category=PART, mask=PART | DETAIL | FIXED | HANDS, mu=0.33, condim=6, roll=0.000035)
# Housing mid-plane to conductive pad, nominal positive-end offset.
PAD = LENGTH / 2 - 2.0 - 0.05
# KiCad depicts the springs collapsed. Free projection and stiffness are
# explicitly provisional parameters, never recovered by widening the case.
PROJECTION = 6.5
SEATED_X = PAD - 25.2


def tint(g, color):
    g.set("rgba", color)


def pack(world, pos, angle):
    b = body(world, "pack", pos, angle, free=True)
    inertia(b, 0.087, (43.0, 0, 5.4), (14.0, 49.0, 50.5))

    def panel(name, center, size):
        tint(box(b, "pack/" + name, center, size, **CASE), DARK)

    # The back is at Z=15. Keys face the actual desk. The opening starts
    # at the tray's datum, with plastic framing both long sides.
    panel("face", (44.0, 0.0, -1.0), (175.0, 46.0, 2.0))
    for j, (x0, x1) in enumerate(((-43.5, -LENGTH / 2), (LENGTH / 2, 131.5))):
        panel(f"shell{j}", ((x0 + x1) * 0.5, 0.0, 7.5), (x1 - x0, 46.0, 15.0))
    for side in (-1, 1):
        panel(
            f"rim{side}",
            (0.0, side * (WIDTH / 2 + 23.0) * 0.5, 7.5),
            (LENGTH, 23.0 - WIDTH / 2, 15.0),
        )
    panel("mat", (38.0, 0.0, -2.3), (149.0, 39.0, 0.6))
    panel("window", (130.8, 0.0, 5.65), (2.4, 26.0, 7.0))
    for i, (x, y, z, sx, sy, sz) in enumerate(KEYS):
        if sx == sy:
            tint(cylinder(b, f"pack/key{i}", (x, y, z), sx / 2, sz, **CASE), DARK)
        else:
            panel(f"key{i}", (x, y, z), (sx, sy, sz))
    # The OK button projects 0.4 mm beyond the surrounding rocker.
    for i in range(20):
        a = i * math.pi / 10
        tint(
            box(
                b,
                f"pack/ring{i}",
                (22.5 + 10.15 * math.cos(a), 10.15 * math.sin(a), -4.1),
                (6.7, 3.19, 3.0),
                a=a,
                **CASE,
            ),
            DARK,
        )
    panel("base", (0, 0, 0.1), (LENGTH, WIDTH, 0.2))
    for sign in (-1, 1):
        lab = str(sign)
        panel("end" + lab, (sign * (LENGTH / 2 - 1.0), 0, 7.5), (2.0, WIDTH, 15.0))
        panel("wall" + lab, (0, sign * (WIDTH / 2 - 0.98), 3.875), (55.51, 1.96, 7.75))
        for i, x in enumerate((-18.34, 18.34)):
            panel(
                "tab" + lab + "/" + str(i),
                (x, sign * (WIDTH / 2 - 0.98), 10.229),
                (6.927, 1.96, 4.958),
            )
        # Positive plate faces the other bay's spring.
        tint(
            box(
                b,
                "pad" + lab,
                (sign * (PAD + 0.025), -sign * 7.25, 6.585),
                (0.05, 7.25, 10.829),
                **CASE,
            ),
            METAL,
        )
        # Four turns, represented by the actual end face and a backing disc.
        spring = body(b, "spring" + lab, (-sign * (27.755 - PROJECTION), -sign * 7.25, 7.25))
        add(
            spring,
            "joint",
            name="deflect" + lab,
            type="slide",
            axis=(-sign, 0, 0),
            range="0 .0045",
            stiffness="145",
            damping=".49",
            armature=".001",
            solreflimit=".002 1",
        )
        inertia(spring, 0.00055, (0.0, 0.0, 0.0), (2.0, 3.0, 3.0))
        tint(
            cylinder(spring, "contact" + lab, (-sign * 0.125, 0, 0), 1.933, 0.25, Q=AXIS, **CASE),
            METAL,
        )
        tint(
            cylinder(
                b,
                "spring-seat" + lab,
                (-sign * 27.63, -sign * 7.25, 7.25),
                5.8,
                0.25,
                Q=AXIS,
                **CASE,
            ),
            METAL,
        )


def cell(world, name, p, heading):
    b = body(world, name, p, heading, free=True)
    inertia(b, 0.023, (-0.4, 0, 0), (5.06, 14.95, 14.95))
    # Z in the STEP is local X here. The end caps are separate contact IDs.
    for label, lo, hi, r, color in (
        ("minus", 0.0, 0.1, 4.75, METAL),
        ("jacket", 0.1, 40.0, 7.15, ".037 .11 .22 1"),
        ("band", 40.0, 49.2, 7.15, ".88 .34 .06 1"),
        ("plus", 49.2, 50.4, 2.7, METAL),
    ):
        tint(
            cylinder(
                b, name + "/" + label, ((lo + hi) / 2 - 25.2, 0.0, 0.0), r, hi - lo, Q=AXIS, **CELL
            ),
            color,
        )


class Remote:
    category = "remote"
    seconds = 45.0
    instruction = (
        "把两节电池分别装入遥控器的空电池仓，负极压住弹簧，正极接触平片，再撤手。",
        "Load both AA cells in the remote pack, negatives at the springs. Release.",
    )

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        angles = rng.uniform(-math.pi, math.pi, 3)
        c, s = np.cos(angles[0]), np.sin(angles[0])
        R = np.array([[c, -s], [s, c]])
        # Sample the centre of the *whole* handset. The AA tray is 44 mm
        # off centre and the IR end may point in any direction.
        center = rng.uniform((411.0, -123.0), (471.0, 123.0))
        home = center - R[:, 0] * 44.0
        points = [[*home.tolist(), REST + 0.015]]
        for _ in (1, 2):
            for _ in range(350):
                xy = rng.uniform((345.0, -151.0), (495.0, 151.0))
                # Reject interference anywhere along the case, not just at
                # the centre of the battery compartment.
                x, y = (xy - home) @ R
                clear = np.hypot(max(-43.5 - x, 0.0, x - 132.0), max(abs(y) - 23.0, 0.0))
                if clear > 40.0 and all(
                    np.linalg.norm(xy - other[:2]) > 66 for other in points[1:]
                ):
                    break
            else:
                raise ValueError("sampled mutually obstructing components")
            points.append([*map(float, xy), 7.165])
        self.layout = dict(
            xyz_mm=points,
            yaw_rad=angles.tolist(),
            source_revision="handheld-aa-v3",
            spring_projection_mm=PROJECTION,
        )
        self.dwell = 0.0
        self.lifted = set()

    def assemble(self, root):
        world = root.find("worldbody")
        table(world)
        pts, angles = self.layout["xyz_mm"], self.layout["yaw_rad"]
        pack(world, pts[0], angles[0])
        for n in (1, 2):
            cell(world, "aa" + str(n), pts[n], angles[n])

    def bind(self, m, d, arms):
        self.hands = [set(arm.pads) for arm in arms]
        self.finger_bodies = finger_bodies(m, arms)
        self.cells = [m.body("aa" + str(i)).id for i in (1, 2)]
        self.ids = {m.geom(i).name: i for i in range(m.ngeom)}
        self.springs = [int(m.joint("deflect" + str(k)).qposadr[0]) for k in (-1, 1)]
        self.pack = m.body("pack").id
        self.members = set(
            self.cells + [self.pack] + [m.body("spring" + str(k)).id for k in (-1, 1)]
        )

    def measure(self, m, d, elapsed):
        touched = {k: set() for k in self.members}
        pairs = set()
        for x, y in d.contact.geom:
            a, b = m.geom_bodyid[[x, y]]
            if a in touched:
                touched[a].add(int(b))
            if b in touched:
                touched[b].add(int(a))
            pairs.add((int(x), int(y)))
            pairs.add((int(y), int(x)))
        travel = 1000 * d.qpos[self.springs]
        for i in self.cells:
            if d.xpos[i, 2] > 0.011 and any(p <= touched[i] for p in self.hands):
                self.lifted.add(i)
        slots = []
        for n, sign in enumerate((-1, 1)):
            lab = str(sign)
            found = None
            for i, k in enumerate(self.cells):
                key = "aa" + str(i + 1)
                p, Q = relative(d, "pack", key)
                if abs(p[1] + sign * 7.25) > 0.95:
                    continue
                aligned = (
                    Q[0, 0] * sign > 0.998
                    and abs(p[0] - sign * SEATED_X) < 0.35
                    and abs(p[2] - 7.35) < 0.45
                )
                plus = (self.ids[key + "/plus"], self.ids["pad" + lab]) in pairs
                minus = (self.ids[key + "/minus"], self.ids["contact" + lab]) in pairs
                if aligned and plus and minus and 0.48 < travel[n] < 2.35:
                    found = i + 1
            slots.append(found)
        released = all(self.finger_bodies.isdisjoint(t) for t in touched.values())
        stable = all(
            np.linalg.norm(d.cvel[k, 3:]) < 0.004 and np.linalg.norm(d.cvel[k, :3]) < 0.2
            for k in self.members
        )
        on_desk = 0 in touched[self.pack] and d.xmat[self.pack, 8] > 0.97
        ok = len(self.lifted) == 2 and set(slots) == {1, 2} and released and stable and on_desk
        self.dwell = self.dwell + elapsed if ok else 0.0
        return dict(
            success=bool(self.dwell >= 0.20),
            lifted=len(self.lifted),
            seated_cells=slots,
            compression_mm=travel.tolist(),
            released=released,
            on_desk=bool(on_desk),
            stable_s=self.dwell,
        )
