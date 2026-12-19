"""Six-ring day planner with a punched, articulated index card.

The leading reinforced strip contains six actual through-holes. A small
foldback clip on the outer edge gives the gripper a physically accessible grip.
"""
import math

import numpy as np

from .parts import add, body, box, cylinder, inertia, relative, table
from .roster import FIXED, HANDS, PART, GUIDE, yaw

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


def wire_segment(node, key, p, q, radius, mask):
    return add(node, "geom", name=key, type="capsule", size=radius*.001,
               fromto=np.r_[p, q]*.001, contype=GUIDE, conaffinity=mask, mass=0,
               group=3, condim=4, friction=".26 .0002 .00001", solref=".0014 1",
               solimp=".97 .999 .00012")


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
        # Near tangency at a post and a die-cut edge, a micron-scale
        # ambiguity can put the manifold on the opposite box face. Resolve
        # the contact normal before computing multiple contact points.
        root.find("option").set("ccd_tolerance", "1e-9")
        w = root.find("worldbody")
        table(w)
        # Flat leather cover and its desk surround.
        box(w, "books", (618., 186., 23.), (172., 236., 46.), a=.05)
        cylinder(w, "pencil cup", (665., -234., 55.), 41., 110.)
        box(w, "pencil tin", (532., -131., 11.), (58., 197., 22.), a=-.094)
        book = body(w, "planner", self.base, self.angle)
        box(book, "binder/cover", (0., 0., 2.), (189., 272., 4.))
        box(book, "binder/bed", (0., 0., 4.5), (181., 265., 1.), mu=.47)
        box(book, "binder/pages", (0., 72., 7.), (152., 101., 4.), mu=.48)
        # Independent metal posts. The tops must pass through the sheet.
        for i, x in enumerate(CENTERS):
            cylinder(book, f"post/{i}", (x, PIN_Y, (TOP+FLOOR)*.5), POST, TOP-FLOOR,
                     category=FIXED, mask=PART | HANDS, mu=.29)
        rail = body(book, "arches", (0., PIVOT, FLOOR))
        add(rail, "joint", name="rings/turn", type="hinge", axis="1 0 0",
            range=(OPEN, 0.), damping=".00163", frictionloss=".000055", armature=".000006",
            solreflimit=".0015 1", solimplimit=".992 .999 .0001")
        inertia(rail, .021, (0., -5.2, 13.), (13., 42., 43.))
        path = arch()
        for i, x in enumerate(CENTERS):
            for j, ((y, z), (y1, z1)) in enumerate(zip(path, path[1:])):
                wire_segment(rail, f"hoop/{i}/{j}", (x, y, z), (x, y1, z1),
                             POST, PART | HANDS)
        # Over-centre spring, with a zero-torque point between the two stops.
        add(book, "site", name="rings/anchor", pos=(.066, .003, .002),
            size=.0001, rgba="0 0 0 0")
        add(rail, "site", name="rings/crank", pos=(.066, .004, .006),
            size=.0001, rgba="0 0 0 0")
        tendon = add(root, "tendon")
        spring = add(tendon, "spatial", name="rings/toggle", stiffness=136.,
                     damping=.018, springlength=.006)
        for k in ("anchor", "crank"):
            add(spring, "site", site="rings/"+k)
        paper = body(w, "punched", self.src, self.heading, free=True)
        inertia(paper, .0021, (0., -1., 0.), (4.33, 42.8, 42.9))
        item = dict(category=PART, mask=FIXED | GUIDE | HANDS,
                    condim=4, mu=.45, ref=.0015)
        box(paper, "card/top", (0., 5.25, 0.), (148., 3.5, .80), **item)
        box(paper, "card/bottom", (0., -6.25, 0.), (148., 5.5, .80), **item)
        for j, (a, b) in enumerate(zip((-74.,)+tuple(x+3.5 for x in CENTERS),
                                       tuple(x-3.5 for x in CENTERS)+(74.,))):
            box(paper, f"card/web{j}", ((a+b)*.5, 0., 0.), (b-a, 7., .8), **item)
        # Match the inscribed polygon of the visible die cut. A coarse
        # circumscribed octagon lets the posts slip into invisible corners.
        half = math.pi/SIDES
        thickness = 1.7
        u = BORE*math.cos(half)+thickness*.5
        width = 2.*BORE*math.sin(half)+.002
        for i, x in enumerate(CENTERS):
            for j in range(SIDES):
                ang = (2*j+1)*half
                box(paper, f"card/hole{i}/{j}", (x+u*math.cos(ang), u*math.sin(ang), 0.),
                    (thickness, width, .8), a=ang, **item)
        # A stiff card flexes at two scored regions. No scripted following of the hand.
        page = paper
        for j, (parent_y, length) in enumerate(((-9., 42.), (-42., 47.))):
            page = body(page, f"leaf{j}", (0., parent_y, 0.))
            add(page, "joint", name=f"leaf/bend{j}", type="hinge", axis="1 0 0",
                stiffness=1.3, damping=".005", armature=".000007", range="-.24 .24")
            inertia(page, .0032 if j == 0 else .0098, (0., -length*(.5 if j == 0 else .78), 0.),
                    (14., 42., 44.) if j == 0 else (19., 27., 32.))
            box(page, f"card/leaf{j}", (0., -length*.5, 0.), (148., length, .76), **item)
        box(page, "clip/fold", (0., 51.-CLIP, 6.7), (26., 12., 13.1),
            category=PART, mask=FIXED | GUIDE | HANDS, mu=.53)
        box(page, "clip/bail", (0., 51.-CLIP+14., 1.22), (18., 20., 1.5), **item)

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
