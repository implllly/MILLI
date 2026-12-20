"""Free handheld IR remote with the back open. See remote_assets/SOURCE.md.

Free 2xAA pack and two interchangeable loose cells. Internal compression is
a single spring coordinate per bay. No snap, placement force or fixture.
"""

import math

import numpy as np

from .finger_contact import finger_bodies
from .parts import body, relative, table
from .remote_keys import REST

LENGTH, WIDTH = 59.51, 32.92

# Housing mid-plane to conductive pad, nominal positive-end offset.
PAD = LENGTH / 2 - 2.0 - 0.05
# KiCad depicts the springs collapsed. Free projection and stiffness are
# explicitly provisional parameters, never recovered by widening the case.
PROJECTION = 6.5
SEATED_X = PAD - 25.2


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
        from engine.catalog import part
        world = root.find("worldbody")
        table(world)
        pts, angles = self.layout["xyz_mm"], self.layout["yaw_rad"]
        for i, name in enumerate(("pack", "aa1", "aa2")):
            component = part("everyday", "remote_aa1" if i else "remote_pack")
            source = component.find("worldbody/body")
            if i == 2:
                for node in source.iter():
                    if node.get("name"):
                        node.set("name", node.get("name").replace("aa1", "aa2"))
            body(world, name, pts[i], angles[i]).extend(source)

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
