"""Two-hook lint filter and a sprung retaining nose in a top loader's service recess."""
import math
import numpy as np

from .finger_contact import finger_bodies
from .parts import body, add, box, cylinder, inertia, relative, table, azimuth
from .roster import PART, FIXED, HANDS, yaw

GRIP = (0., 0., 14.82)
PIVOT = (0., -46., 3.4)
HOOKS = (-12.5, 12.5)
TUB = (221., 97., 153.)
CATCH = 64


class Laundry:
    category = "laundry"
    seconds = 20.
    instruction = ("拿起绒毛滤网，将两个底脚挂入洗衣机卡槽，压下上缘直到卡扣弹回，再松手。",
                   "Fit both hooks into the lint-filter recess, press the opposite edge until it snaps in, then release.")

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        self.angle = float(rng.uniform(-.068, .068))
        self.center = np.array([rng.uniform(340.,359.), rng.uniform(70., 84.), 16.])
        self.src = np.array([rng.uniform(328., 368.), rng.uniform(-131.,-109.), 2.29])
        self.heading = float(rng.uniform(-.36, .36))
        self.layout = dict(base=self.center.tolist(), yaw=self.angle, heading=self.heading,
                           source=self.src.tolist(), hooks=HOOKS, pivot=PIVOT, grip=GRIP,
                           tub=TUB, variant=int(rng.integers(3)))
        self.dst = self.center
        self.lifted = self.hooked = self.compressed = False
        self.dwell = 0.
        self.peak = 0.

    def assemble(self, root):
        w = root.find("worldbody")
        # The worktop is to the right of the appliance, with a folded towel.
        box(w, "worktop", (428., -354., -15.), (850., 598., 30.))
        box(w, "towel", (373., -184., 1.125), (237., 256., 2.25), mu=.8, a=.03)
        box(w, "linens", (676., -341., 51.), (247., 231., 102.), a=.11)
        cylinder(w, "bottle", (555., -128., 84.), 45., 168.)
        base = body(w, "washer", self.center, self.angle)
        box(w, "underlay", (74., 177.6, -15.), (398., 464.8, 30.))
        box(base, "washer/chassis", (178., 99., -187.), (475., 396., 187.))
        box(base, "washer/cabinet", (-46., 99., -49.), (26., 396., 92.))
        box(base, "washer/side", (183., -84., -49.), (433., 28., 92.))
        box(base, "washer/opposite", (183., 282., -49.), (433., 28., 92.))
        box(base, "washer/lid", (409., 96., 187.), (22., 341., 355.))
        # Anti-snag chassis around the recessed filter. The tub cutout remains open.
        X, Y, R = TUB
        box(base, "washer/bay", (0, -3., -5.5), (46., 124., 11.))
        box(base, "washer/edge", (-40.4, 99., -1.25), (38.4, 396., 21.5))
        box(base, "washer/ledge", (39.5, 99., -1.25), (36.6, 396., 21.5))
        box(base, "washer/front", (0., -75., -1.25), (42.7, 47., 21.5))
        box(base, "washer/trim", (0., 176., -1.25), (42.7, 242., 21.5))
        box(base, "washer/right", (238., -78., -1.25), (361., 40., 21.5))
        box(base, "washer/left", (238., 274., -1.25), (361., 46., 21.5))
        box(base, "washer/rear", (388., 98., -1.25), (48., 320., 21.5))
        for j in range(40):
            a = j*2*math.pi/40
            box(base, f"washer/rim{j}", (X+159.*math.cos(a), Y+159.*math.sin(a), -41.),
                (12., 25., 108.), a=a)
        cylinder(base, "washer/basket", (X,Y,-92.), R, 3.)
        for i, x in enumerate(HOOKS):
            # The heel abuts the blind end of each socket. Without this face
            # the cartridge can slide behind the latch instead of camming it.
            box(base, f"slot/heel{i}", (x, -50.8, 3.17), (9.5, 1.45, 6.34))
            box(base, f"slot/lip{i}", (x, -47.3, 8.02), (9.5, 6.15, 3.36))
            for sign in (-1., 1.):
                box(base, f"slot/side{i}/{sign}", (x+sign*4.54, -47.3, 3.17),
                    (1.42, 6.15, 6.34))
        for sign in (-1., 1.):
            box(base, f"slot/guide{sign}", (sign*20.88, 1., 3.62), (1.12, 84., 7.24))
        # The sprung catch moves away as the far lip rides over its radius.
        latch = body(base, "latch", (0., 45.94, 10.90))
        add(latch, "joint", name="catch/travel", type="slide", axis="0 1 0",
            range="0 .0032", stiffness="713", springref="-.00018", damping="2.4",
            solreflimit=".0015 1", solimplimit=".99 .999 .0001")
        inertia(latch, .0042, (0., 2., -.42), (2.7, 5.60, 6.1))
        cylinder(latch, "catch/nose", (0., 0., 0.), 1.66, 15.8,
                 category=CATCH, mask=PART | HANDS, mu=.19,
                 Q=np.array([[0.,0.,1.], [0.,1.,0.], [-1.,0.,0.]]))
        box(latch, "catch/sled", (0., 2.86, -.93), (15.8, 4.26, 4.8),
            category=CATCH, mask=PART | HANDS, mu=.21)
        mesh = body(w, "filter", self.src, self.heading, free=True)
        inertia(mesh, .048, (0., -1., 5.53), (28.6, 13.8, 31.2))
        kw = dict(category=PART, mask=FIXED | CATCH | HANDS, mu=.29)
        for sign in (-1, 1):
            box(mesh, f"frame/strip{sign}", (sign*17.9, 0., 4.41), (3.74, 86., 8.82), **kw)
            box(mesh, f"frame/end{sign}", (0., sign*41.49, 4.41), (33., 3.02, 8.82), **kw)
        box(mesh, "frame/grate", (0., 0., 4.56), (32.5, 80., 3.99), **kw)
        box(mesh, "frame/bridge", (0., 0., 8.14), (34., 14., 3.21), **kw)
        box(mesh, "frame/pinch", GRIP, (25., 11.8, 10.15), **kw)
        box(mesh, "frame/lock", (0., 43.99, 7.01), (14.4, 3.14, 3.7), **kw)
        for i, x in enumerate(HOOKS):
            box(mesh, f"frame/toe{i}", (x, -46., 3.51), (6.55, 7.78, 2.91), **kw)

    def bind(self, m, d, arms):
        self.guards = finger_bodies(m, arms, guards_only=True)
        self.pads = [set(a.pads) for a in arms]
        self.filter_id = m.body("filter").id
        self.tips = [a.tcp for a in arms]
        self.latch_id = m.body("latch").id

    def measure(self, m, d, elapsed):
        pos, Q = relative(d, "washer", "filter")
        touched = set()
        for a, b in m.geom_bodyid[d.contact.geom]:
            if a == self.filter_id:
                touched.add(int(b))
            if b == self.filter_id:
                touched.add(int(a))
        if any(h <= touched for h in self.pads) and pos[2] > 13.:
            self.lifted = True
        under = []
        for x in HOOKS:
            ctr = pos + Q @ np.array([x, -46., 3.51])
            under.append(bool(abs(ctr[0]-x) < .64 and -46.97 < ctr[1] < -44.86 and
                              2.89 < ctr[2] < 4.81))
        if self.lifted and all(under):
            self.hooked = True
        travel = float(d.joint("catch/travel").qpos[0])*1000
        if self.hooked and self.latch_id in touched:
            self.peak = max(self.peak, travel)
        if self.peak > .43:
            self.compressed = True
        heights = [(pos+Q @ np.array([x, y, 0.]))[2] for x in (-18., 18.) for y in (-41.,41.)]
        level = max(abs(x) for x in heights) < .35
        latched = self.compressed and abs(travel) < .18 and abs(pos[1]) < .51
        away = self.guards.isdisjoint(touched) and all(d.site_xpos[s][2] > .078 for s in self.tips)
        good = all(under) and level and latched and away
        self.dwell = self.dwell+elapsed if good else 0.
        return dict(success=bool(self.dwell >= .15), lifted=self.lifted, hooks=under,
                    pressed=self.compressed, latched=bool(latched), flush=bool(level),
                    offset_mm=pos.tolist(), angle_deg=azimuth(Q), travel_mm=travel, peak_travel_mm=self.peak,
                    corner_heights_mm=[float(x) for x in heights], released=bool(away),
                    stable_s=self.dwell)

    def review(self):
        p = np.array([.351, -.021, .023])
        return p+[-.257, .190, .146], p, 28.
