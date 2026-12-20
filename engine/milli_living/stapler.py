"""Top-loading desk stapler. The cover retracts a sprung magazine follower.

The strip is one bonded U-section, matching consumables as supplied in a rack.
No score is granted for firing a staple. This task ends at successful reload.
"""
from math import degrees
import numpy as np

from .finger_contact import finger_bodies
from .parts import relative
from .roster import yaw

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
        from .components import assemble_parts
        assemble_parts(root, "stapler", {
            "stapler": (self.center, self.angle),
            "staples": (self.src, self.heading),
        })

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
