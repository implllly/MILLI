"""A laid-flat open-end zipper with independently retained links.

This is a reduced mechanical model. A garment on a flat support constrains
the terminal and the lane of each tape. The slider's taper closes one link
at a time. A spring-loaded tooth head rides over a small keeper; after the
slider passes, outward elastic tension is still applied. No script sets
engagement or copies slider travel into the link coordinates.
"""
import numpy as np

from .finger_contact import finger_bodies

TEETH, KEEP, PIN, RAIL, SLIDE = 64, 128, 256, 512, 1024
OPEN_X = -7.40
PITCH = 5.20
ROW = tuple(30.+PITCH*i for i in range(18))
FLEX = tuple(max(0., 1.-i/9.) for i in range(len(ROW)))
LIMIT = ROW[-1]+12.
STOP = -10.40
GRIP = (-25.5, -2., 8.9)
TAB = (0., .8, 10.85)
CAM = ((-3.62, -7.85), (-3.62, -3.95), (-9.86, 9.73))


class Wardrobe:
    category = "wardrobe"
    seconds = 23.
    instruction = ("平放牛仔外套，将插销穿过拉头送进底盒，再握住拉片沿链带拉合并松手。",
                   "Seat the insertion pin in the retainer box, pull the slider along the denim jacket and release.")

    def __init__(self, seed):
        rng = np.random.default_rng(seed)
        self.seed = int(seed)
        self.angle = float(rng.uniform(-.094, .094))
        self.center = np.array([rng.uniform(341., 369.), rng.uniform(-89., -66.), 0.])
        self.shift = np.array([-rng.uniform(16., 29.), rng.uniform(21.9, 23.1), 0.])
        self.layout = dict(base=self.center.tolist(), yaw=self.angle, row=ROW, pitch=PITCH,
                           initial=self.shift.tolist(), stop=STOP, grip=GRIP, tab=TAB,
                           cam=CAM, travel=LIMIT, opened=OPEN_X, variant=int(rng.integers(3)))
        self.dst = self.center+[0., 9., 3.]
        self.gripped = self.seated = self.pulled = False
        self.dwell = 0.

    def assemble(self, root):
        from .components import assemble_parts
        assemble_parts(root, "zipper", {
            "garment": (self.center, self.angle),
        })

    def initial(self, m, d):
        d.joint("tape/across").qpos[0] = self.shift[0]*.001
        d.joint("tape/along").qpos[0] = self.shift[1]*.001
        for i, u in enumerate(FLEX):
            d.joint(f"link/{i}").qpos[0] = self.shift[0]*u*.001

    def bind(self, m, d, arms):
        self.finger_bodies = finger_bodies(m, arms)
        self.pads = [set(a.pads) for a in arms]
        self.tips = [a.tcp for a in arms]
        self.fold = {m.geom("pin/fold"+str(i)).id for i in (-1, 1)}
        self.fold |= {m.geom(k).id for k in ("pin/fold/roof", "pin/blade", "pin/tape")}
        self.pull = {m.geom(k).id for k in ("slider/pull", "pendant/lever", "slider/top")}
        self.fingers = set.union(*self.pads)
        self.links = [int(m.joint(f"link/{i}").qposadr[0]) for i in range(len(ROW))]
        self.springs = [int(m.joint(f"spring/{i}").qposadr[0]) for i in range(len(ROW))]

    def measure(self, m, d, elapsed):
        x, y, travel = (1000*float(d.joint(k).qpos[0])
                        for k in ("tape/across", "tape/along", "slider/travel"))
        pins, grip = set(), set()
        for a, b in d.contact.geom:
            for i, j in ((a, b), (b, a)):
                if i in self.fold:
                    pins.add(int(m.geom_bodyid[j]))
                if i in self.pull:
                    grip.add(int(m.geom_bodyid[j]))
        self.gripped |= bool(self.fingers & pins)
        engaged = abs(x) < .58 and -.35 < y < .63
        self.seated |= self.gripped and engaged and travel < 1.0
        self.pulled |= self.seated and bool(self.fingers & grip) and travel > 12.
        shifts = d.qpos[self.links]*1000.
        dz = d.qpos[self.springs]*1000.
        locked = (shifts > 4.05) & (shifts < 5.36) & (np.abs(dz) < .115)
        clean = self.finger_bodies.isdisjoint(grip | pins) and all(d.site_xpos[s][2] > .052 for s in self.tips)
        good = (self.pulled and engaged and clean and travel >= LIMIT-1.4 and locked.all())
        self.dwell = self.dwell+elapsed if good else 0.
        return dict(success=bool(self.dwell >= .18), inserted=bool(engaged),
                    captured_pin=self.gripped, seated_before_pull=self.seated,
                    moved_slider=self.pulled, pin_xy_mm=[x, y], slider_mm=travel,
                    closed=locked.tolist(), n_closed=int(sum(locked)), released=bool(clean),
                    stable_s=self.dwell)

    def review(self):
        p = self.center*.001+[0., .058, .006]
        return p+[.218, .079, .153], p, 36.
