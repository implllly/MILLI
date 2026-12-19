"""Top-loading desk stapler. The cover retracts a sprung magazine follower.

The strip is one bonded U-section, matching consumables as supplied in a rack.
No score is granted for firing a staple. This task ends at successful reload.
"""
from math import degrees
import numpy as np

from .finger_contact import finger_bodies
from .parts import add, body, box, cylinder, inertia, relative, table, azimuth, wrap
from .roster import FIXED, HANDS, PART, GUIDE, DETAIL, yaw

DECK = 21.
END = -50.
AXLE = 55.
OPEN = 1.91
LENGTH = 33.60
GAP = 13.9
CROWN = 12.82


class Stapler:
    category = "stapler"
    seconds = 20.
    instruction = ("将一条订书钉两脚朝下装进导轨，压下仓盖，使推块将整条钉送至前端。",
                   "Place the U-shaped strip over the guide, close the cover and let the follower feed the strip to the front.")

    def __init__(self, seed):
        rng = np.random.default_rng(seed)
        self.seed = int(seed)
        self.center = np.array([rng.uniform(337, 364), rng.uniform(4., 39.), 0.])
        self.angle = float(rng.uniform(-.195, .175))
        self.src = np.array([rng.uniform(333., 391.), rng.uniform(-141., -91.), 1.545])
        self.heading = float(rng.uniform(-.42, .42))
        self.dst = self.center+yaw(self.angle) @ [0., rng.uniform(-22., -8.), DECK]
        self.layout = dict(base=self.center.tolist(), angle=self.angle, source=self.src.tolist(),
                           heading=self.heading, variant=int(rng.integers(3)), axle=AXLE, deck=DECK,
                           front=END, length=LENGTH, width=CROWN, gap=GAP)
        self.lifted = self.loaded = False
        self.dwell = 0.

    def assemble(self, root):
        w = root.find("worldbody")
        table(w)
        box(w, "paper pad", (385., 5., .75), (324., 436., 1.5))
        box(w, "tape dispenser", (573., 176., 33.), (65., 138., 66.), a=-.11)
        box(w, "refills", (491., -91., 12.5), (69., 118., 22.), a=.18)
        box(w, "letters", (678., -32., 18.), (159., 226., 36.), a=.24)
        base = body(w, "stapler", self.center, self.angle)
        # Non-slip base, fixed to the desk, and a bridge giving clearance under
        # the magazine. The vertical faces bound both staple legs individually.
        box(base, "stapler/sole", (0, 0, 5.8), (36., 142., 8.6))
        box(base, "stapler/head", (0, 54., 17.5), (30., 25., 16.))
        box(base, "magazine/bed", (0, -1., DECK-2.), (18.5, 109., 4.))
        box(base, "magazine/end", (0, END-1., DECK+3.3), (18.5, 2., 6.6))
        box(base, "magazine/rib", (0., -6., DECK+2.60), (10.67, 87.5, 5.2))
        for k in (-1, 1):
            box(base, f"magazine/side{k}", (k*(GAP*.5+1.), -6., DECK+2.04),
                (2., 90., 4.08))
        lid = body(base, "cover", (0, AXLE, 28.8))
        add(lid, "joint", name="cover/hinge", type="hinge", axis="1 0 0",
            range=(-OPEN, 0.), damping=".011", armature=".000045", frictionloss=".00033",
            solreflimit=".0016 1")
        inertia(lid, .047, (0., -54., 6.1), (34., 12., 35.))
        box(lid, "cover/hood", (0., -54., 7.2), (29.8, 116., 14.4),
            category=GUIDE, mask=PART | HANDS, ref=.0018)
        # The spring-loaded slide straddles the fixed center rib. The inequality
        # on the pull-back linkage goes slack once the follower meets the strip.
        shoe = body(base, "follower", (0., 0., DECK))
        add(shoe, "joint", type="slide", name="follower/travel", axis="0 1 0",
            range="-.046 .040", stiffness="1.9", springref="-.059", damping="1.15",
            solreflimit=".0015 1")
        inertia(shoe, .006, (0., 0., 3.6), (3., 5., 5.))
        box(shoe, "shoe/bridge", (0., 0., 5.96), (13., 6., 1.33),
            category=DETAIL, mask=PART | HANDS)
        for sign in (-1, 1):
            box(shoe, f"shoe/leg{sign}", (sign*6.05, 0., 2.81), (1.03, 6., 5.2),
                category=DETAIL, mask=PART | HANDS)
        tendon = add(root, "tendon")
        strap = add(tendon, "fixed", name="strap", limited="true",
                    range="-.046 .080", solreflimit=".0016 1")
        add(strap, "joint", joint="cover/hinge", coef=".043")
        add(strap, "joint", joint="follower/travel", coef="1")
        strip = body(w, "staples", self.src, self.heading, free=True)
        inertia(strip, .00272, (0., 0., 4.47), (10., 5.67, 11.))
        kw = dict(category=PART, mask=FIXED | DETAIL | GUIDE | HANDS,
                  mu=.21, ref=.0015)
        box(strip, "rack/crown", (0., 0., 6.14), (CROWN, LENGTH, .56), **kw)
        for sign in (-1, 1):
            box(strip, f"rack/leg{sign}", (sign*6.13, 0., 2.95), (.56, LENGTH, 5.90), **kw)

    def bind(self, m, d, arms):
        self.guards = finger_bodies(m, arms, guards_only=True)
        self.strip_id = m.body("staples").id
        self.pusher = m.body("follower").id
        self.pads = [set(a.pads) for a in arms]
        self.tips = [a.tcp for a in arms]

    def initial(self, m, d):
        d.joint("cover/hinge").qpos[0] = -OPEN+.001
        d.joint("follower/travel").qpos[0] = OPEN*.043-.046

    def measure(self, m, d, elapsed):
        p, Q = relative(d, "stapler", "staples")
        touched = set()
        for a, b in m.geom_bodyid[d.contact.geom]:
            if a == self.strip_id:
                touched.add(int(b))
            if b == self.strip_id:
                touched.add(int(a))
        if any(t <= touched for t in self.pads) and p[2] > DECK+8.:
            self.lifted = True
        angle = -degrees(float(d.joint("cover/hinge").qpos[0]))
        forward = float(p[1] - LENGTH*.5 - END)
        y = 1000.*float(d.joint("follower/travel").qpos[0])
        errors = [float(abs(p[0]+j*Q[0, 1]*LENGTH*.5)) for j in (-1, 1)]
        seated = (max(errors) <= .58 and abs(p[2]-DECK) < .26 and Q[2, 2] > .998
                  and -.08 < forward < 43.)
        if self.lifted and seated and angle > 70.:
            self.loaded = True
        fed = self.pusher in touched and -.1 < forward < .38 and abs(y+13.4) < .46
        free = self.guards.isdisjoint(touched) and all(d.site_xpos[t][2] > .069 for t in self.tips)
        ok = self.loaded and seated and fed and abs(angle) < 1.2 and free
        self.dwell = self.dwell+elapsed if ok else 0.
        return dict(success=bool(self.dwell >= .15), lifted=self.lifted, loaded=self.loaded,
                    in_guide=bool(seated), tip_offsets_mm=errors, delta_z_mm=float(p[2]-DECK),
                    stop_gap_mm=forward, follower_mm=y, in_feed_contact=bool(fed), open_deg=angle,
                    released=bool(free), stable_s=self.dwell)

    def review(self):
        p = self.center*.001+[-.003, -.027, .038]
        return p+[-.287, -.095, .259], p, 34.
