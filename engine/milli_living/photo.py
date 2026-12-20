"""A three-lug, quarter-turn-style interchangeable camera lens.

The geometry defines a generic compact mount. It is not a fit model for a
commercial camera system. The camera back is nested in a shallow padded rest.
"""
import math

import numpy as np

from .finger_contact import finger_bodies
from .parts import azimuth, body, relative, wrap

LUGS = ((30., 24.), (145., 31.), (267., 21.))
TURN = 47.
PIN = -61.
R_PIN = 23.1
SEAT = 46.
REAR = 7.2
SLOT = 5.2


class Photo:
    category = "photo"
    instruction = ("将镜头从垫上拿起，对准机身标记，插入后旋转至锁销落位，再松手撤离。",
                   "Lift the lens, index the mount, insert, rotate until the pin engages and release.")
    seconds = 20.

    def __init__(self, seed):
        rng = np.random.default_rng(seed)
        sign = int(rng.choice([-1, 1]))
        self.style = int(rng.integers(3))
        if self.style == 0:
            target = (rng.uniform(347, 374), sign*rng.uniform(3, 25))
            source = (rng.uniform(348, 378), sign*rng.uniform(143, 160))
        elif self.style == 1:
            target = (rng.uniform(361, 395), sign*rng.uniform(111, 134))
            source = (rng.uniform(336, 358), -sign*rng.uniform(6, 24))
        else:
            target = (rng.uniform(343, 363), -sign*rng.uniform(0, 9))
            source = (rng.uniform(372, 398), sign*rng.uniform(114, 136))
        self.dst = [float(target[0]), float(target[1]), SEAT]
        self.src = [float(source[0]), float(source[1]), REAR+.025]
        self.angle = float((1 if self.style != 1 else -1)*math.pi/2 + rng.uniform(-.43, .43))
        self.yaw = float(self.angle + rng.uniform(-.43, .43))
        self.seed = int(seed)
        self.layout = dict(camera=self.dst, lens=self.src, camera_yaw=self.angle,
                           lens_yaw=self.yaw, variant=self.style,
                           lugs=LUGS, stop=TURN, pin=PIN, radius=R_PIN, notch=SLOT)
        self.lifted = self.inserted = self.locked = False
        self.dwell = 0.

    def assemble(self, root):
        from .components import assemble_parts
        assemble_parts(root, "lens", {
            "camera": (self.dst, self.angle),
            "lens": (self.src, self.yaw),
        })

    def bind(self, m, d, arms):
        self.lens_id = m.body("lens").id
        self.finger_bodies = finger_bodies(m, arms)
        self.hands = [set(a.pads) for a in arms]
        self.tips = [a.tcp for a in arms]
        self.pin = int(m.joint("pin/slide").qposadr[0])
        self.vel = int(m.joint("lens/free").dofadr[0])

    def measure(self, m, d, elapsed):
        p, Q = relative(d, "camera", "lens")
        err = float(np.linalg.norm(p[:2]))
        deg = azimuth(Q)
        tilt = math.degrees(math.acos(np.clip(Q[2, 2], -1., 1.)))
        pin_height = 1.16 + 1000*float(d.qpos[self.pin])
        touched = set()
        for a, b in m.geom_bodyid[d.contact.geom]:
            if a == self.lens_id:
                touched.add(int(b))
            if b == self.lens_id:
                touched.add(int(a))
        gripped = any(s <= touched for s in self.hands)
        if gripped and p[2] > 7.:
            self.lifted = True
        seated = err < .88 and abs(p[2]) < .42 and tilt < 1.2
        if self.lifted and seated and abs(wrap(deg)) <= 5.:
            self.inserted = True
        locked = bool(self.inserted and seated and
                      abs(wrap(deg-TURN)) < 3.5 and pin_height > .82)
        self.locked |= locked
        near = min(np.linalg.norm(d.site_xpos[s]-d.xpos[self.lens_id]) for s in self.tips)
        free = self.finger_bodies.isdisjoint(touched) and near > .068
        still = (np.linalg.norm(d.qvel[self.vel:self.vel+3]) < .004 and
                 np.linalg.norm(d.qvel[self.vel+3:self.vel+6]) < .1)
        self.dwell = self.dwell+elapsed if locked and free and still else 0.
        return dict(success=bool(self.dwell >= .15), lifted=self.lifted, inserted=self.inserted,
                    latched=locked, released=bool(free), lateral_mm=err, height_mm=float(p[2]),
                    turn_deg=deg, tilt_deg=tilt, lock_bolt_mm=pin_height, stable_s=self.dwell)

    def review(self):
        x, y, z = np.array(self.dst)*.001
        u, v, _ = np.array(self.src)*.001
        center = np.array([(x+u)*.5, .5*(y+v), .033])
        return center+[-.25, -.114, .286], center, 41.
