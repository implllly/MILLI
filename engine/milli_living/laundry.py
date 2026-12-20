"""Two-hook lint filter and a sprung retaining nose in a top loader's service recess."""
import numpy as np

from .finger_contact import finger_bodies
from .parts import relative, azimuth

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
        from .components import assemble_parts
        assemble_parts(root, "lint_filter", {
            "washer": (self.center, self.angle),
            "filter": (self.src, self.heading),
        })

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
