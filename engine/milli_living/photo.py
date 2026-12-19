"""A three-lug, quarter-turn-style interchangeable camera lens.

The geometry defines a generic compact mount. It is not a fit model for a
commercial camera system. The camera back is nested in a shallow padded rest.
"""
import math

import numpy as np

from .finger_contact import finger_bodies
from .parts import (add, arc, azimuth, body, box, cylinder, inertia, offset, relative,
                    table, wrap)
from .roster import DETAIL, FIXED, HANDS, PART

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
        w = root.find("worldbody")
        # The padded region is 2.8 mm proud of the wood. Obstacles are also
        # physical keep-outs, including the low items at the mat's far edge.
        table(w, -2.8)
        box(w, "pad", (337., 0., -1.4), (417., 564., 2.8), mu=.72, ref=.002)
        box(w, "shelf", (749., 49., 19.), (127., 536., 44.))
        box(w, "books", (605., -214., 29.2), (153., 212., 64.))
        cylinder(w, "pot", (664., 327., 35.), 44., 76.)
        cylinder(w, "spare", (612., 186., 52.), 36., 110.)
        cylinder(w, "cap", (485., -177., 4.3), 28., 8.6)
        from .parts import shape
        from .roster import yaw
        roll = yaw(math.radians(-104.)) @ np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])
        shape(w, "ellipsoid", "blower/bulb", (483., 196., 22.4), (22.4, 22.4, 34.), Q=roll)
        cylinder(w, "blower/pipe", (468., 138., 22.4), 6., 57., Q=roll)
        cam = body(w, "camera", self.dst, self.angle)
        # The back rest fixes the camera. The front face and grip stand proud.
        box(cam, "camera/shell", (6, 0, -27), (124, 71, 35))
        box(cam, "camera/grip", (-43, 0, -15.5), (24, 69, 52))
        box(cam, "camera/dial", (52, 38, -25), (25, 9, 20))
        arc(cam, "mount/socket", 21.50, 27., -9.6, 0, step=12.)
        cylinder(cam, "mount/baffle", (0, 0, -9.1), 21.5, 1.2)
        for i, (a, width) in enumerate(LUGS):
            b, later = LUGS[(i+1) % len(LUGS)]
            if b < a:
                b += 360.
            arc(cam, f"mount/lip{i}", 19.05, 21.6, -2.4, 0,
                a+width/2+4.25, b-later/2-4.25, step=9.)
            # A positive stop at the end of each bayonet track.
            stop = a+width*.5+TURN+.9
            arc(cam, f"mount/stop{i}", 19.3, 21.6, -5.4, -2.36, stop, stop+4.)
        pin = body(cam, "pin", offset([0, 0, 0], R_PIN, PIN))
        add(pin, "joint", name="pin/slide", type="slide", axis="0 0 1",
            range="-.00145 0", stiffness="540", damping="1.9", springref=".00036",
            solreflimit=".0014 1", solimplimit=".97 .999 .00004")
        inertia(pin, .003, (0, 0, -.8), (1.9, 1.9, 1.))
        cylinder(pin, "pin/lock", (0, 0, .12), .91, 2.08,
                 category=0, mask=PART, mu=.18)
        lens = body(w, "lens", self.src, self.yaw, free=True)
        inertia(lens, .157, (0, 0, 20.), (19.8, 19.8, 20.))
        opts = dict(category=PART, mask=FIXED | DETAIL | HANDS, mu=.26)
        cylinder(lens, "lens/rear", (0, 0, -3.5), 18.50, 7.4, **opts)
        for i, (a, width) in enumerate(LUGS):
            arc(lens, f"lens/lug{i}", 18., 20.92, -4.90, -2.88,
                a-width*.5, a+width*.5, step=8., **opts)
        slot = PIN-TURN
        # The recessed tail of the lock bolt has its own void, not a decal.
        arc(lens, "lens/flange", 20.85, 25.30, 0., 2.86,
            slot+SLOT, slot+360.-SLOT, step=12., **opts)
        cylinder(lens, "lens/base", (0, 0, 4.9), 26.2, 4.2, **opts)
        cylinder(lens, "lens/focus", (0, 0, 21.), 28.4, 28.4, **opts)
        cylinder(lens, "lens/front", (0, 0, 40.), 27.5, 10., **opts)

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
