"""Six-ring day planner with a punched, articulated index card.

The leading reinforced strip contains six actual through-holes. A small
foldback clip on the outer edge gives the gripper a physically accessible grip.
"""
import math

import numpy as np

from .parts import relative
from .roster import yaw

CENTERS = (-54., -35., -16., 16., 35., 54.)
PIN_Y = -10.0
PIVOT = 10.
POST = 1.36
BORE = 3.34
TOP = 24.
FLOOR = 5.
SHOULDER = 8.2
OPEN = -1.14
EDGE = 98.
CLIP = 92.
SIDES = 44


def arch():
    """Centerline on a captive D-ring. Coordinates relative to the rail axis."""
    a = [(0., 0.), (0., TOP-FLOOR)]
    for i in range(1, 13):
        t = i*math.pi/12.
        a.append((-10.+10.*math.cos(t), TOP-FLOOR+7.2*math.sin(t)))
    return a


class Desk:
    category = "desk"
    seconds = 23.
    instruction = ("夹住活页外沿的长尾夹，将六个孔全部套入立柱，松手并合上书环。",
                   "Grip the foldback clip, slip all six holes over their posts, release and close the rings.")

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        self.angle = float(rng.uniform(-.13, .13))
        self.base = np.array([rng.uniform(360., 384.), rng.uniform(-14., 23.), 0.])
        self.src = self.base+yaw(self.angle) @ np.array([rng.uniform(-15., 15.),
                          -rng.uniform(48., 64.), FLOOR+.46])
        self.heading = self.angle+float(rng.uniform(-.122, .122))
        self.dst = self.base+yaw(self.angle) @ np.array([0., PIN_Y, FLOOR+.4])
        self.layout = dict(spine=self.base.tolist(), angle=self.angle, post_y=PIN_Y, floor=FLOOR,
                           pivot=PIVOT, centers=CENTERS, post=POST, bore=BORE, bore_sides=SIDES,
                           arch=arch(), tip=TOP, clip=CLIP, edge=EDGE,
                           paper=self.src.tolist(), yaw=self.heading, variant=int(rng.integers(3)))
        self.lifted = self.threaded = False
        self.dwell = 0.

    def assemble(self, root):
        from .components import assemble_parts
        root.find("option").set("ccd_tolerance", "1e-9")
        assemble_parts(root, "binder", {
            "planner": (self.base, self.angle),
            "punched": (self.src, self.heading),
        })

    def initial(self, m, d):
        d.joint("rings/turn").qpos[0] = OPEN+.001

    def bind(self, m, d, arms):
        self.pads = [set(a.pads) for a in arms]
        self.clip = m.geom("clip/fold").id
        self.tips = [a.tcp for a in arms]

    def measure(self, m, d, elapsed):
        p, R = relative(d, "planner", "punched")
        # Intersect the actual post axis with the plane of each aperture.
        holes, errors, heights = [], [], []
        for x in CENTERS:
            center = p+R[:, 0]*x
            normal = R[:, 2]
            h = float(center[2])
            if abs(normal[2]) > .05:
                h -= float((np.array([x, PIN_Y])-center[:2]) @ normal[:2])/normal[2]
            err = float(np.linalg.norm([x-center[0], PIN_Y-center[1], h-center[2]]))
            errors.append(err)
            heights.append(h)
            holes.append(bool(normal[2] > .88 and err+POST/normal[2] < BORE and
                              FLOOR-.1 < h < TOP-.5))
        touched = set()
        for a, b in d.contact.geom:
            if a == self.clip:
                touched.add(int(m.geom_bodyid[b]))
            if b == self.clip:
                touched.add(int(m.geom_bodyid[a]))
        angle = math.degrees(float(d.joint("rings/turn").qpos[0]))
        if any(g <= touched for g in self.pads) and p[2] > TOP+2.:
            self.lifted = True
        if self.lifted and all(holes) and angle < -40.:
            self.threaded = True
        closed = abs(angle) < 1.25 and abs(d.joint("rings/turn").qvel[0]) < .05
        released = all(d.site_xpos[i][2] > .067 for i in self.tips) and not touched
        good = self.threaded and all(holes) and max(heights) < 7.5 and closed and released
        self.dwell = self.dwell+elapsed if good else 0.
        return dict(success=bool(self.dwell >= .16), lifted=self.lifted,
                    threaded=self.threaded, holes=holes, n_holes=sum(holes),
                    offsets_mm=errors, heights_mm=heights, open_deg=-angle,
                    released=bool(released), stable_s=self.dwell)

    def review(self):
        p = self.base*.001+[.002, -.02, .011]
        return p+[-.151, -.049, .398], p, 38.
