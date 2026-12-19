"""A laid-flat open-end zipper with independently retained links.

This is a reduced mechanical model. A garment on a flat support constrains
the terminal and the lane of each tape. The slider's taper closes one link
at a time. A spring-loaded tooth head rides over a small keeper; after the
slider passes, outward elastic tension is still applied. No script sets
engagement or copies slider travel into the link coordinates.
"""
import math
import numpy as np

from .finger_contact import finger_bodies
from .parts import add, body, box, cylinder, inertia, shape, table
from .roster import HANDS, yaw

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
        w = root.find("worldbody")
        table(w)
        zipper = body(w, "garment", self.center, self.angle)
        box(zipper, "denim/far", (115., 92., .91), (220., 318., 1.82))
        box(zipper, "denim/near", (-98., 92., .87), (174., 318., 1.74))
        box(zipper, "denim/cuff", (188., 98., 9.), (66., 168., 14.), a=.18)
        box(w, "notions", (620., -169., 25.), (153., 180., 50.), a=-.15)
        # A real open retainer slot and end wall. The flat tape exits through
        # the slit beneath the outer guide.
        housing = dict(category=RAIL, mask=PIN | HANDS, mu=.26)
        box(zipper, "box/floor", (-.31, -8.85, 2.19), (9.64, 6.0, .62), **housing)
        box(zipper, "box/end", (-.31, STOP-.72, 3.72), (9.64, 1.44, 3.67), **housing)
        box(zipper, "box/outer", (-4.06, -8.37, 4.33), (1.51, 4.62, 2.7), **housing)
        box(zipper, "box/inner", (1.52, -8.37, 3.85), (5.00, 4.62, 3.91), **housing)
        box(zipper, "box/roof", (-.31, -8.49, 5.89), (9.64, 5.48, .70), **housing)
        tape = body(zipper, "loose_end", (0, 0, 0))
        for index, axis, bounds in (("across", (1., 0., 0.), (-.038, .009)),
                                    ("along", (0., 1., 0.), (-.003, .032))):
            add(tape, "joint", name="tape/"+index, type="slide", axis=axis,
                range=bounds, damping=".57", frictionloss=".115", armature=".0005",
                solreflimit=".0015 1")
        inertia(tape, .011, (-15., -2., 4.), (7., 13., 14.))
        box(tape, "pin/blade", (-2.18, -2.05, 3.98), (1.72, 16.50, 2.35),
            category=PIN, mask=SLIDE | RAIL | HANDS, mu=.22)
        for sg in (-1, 1):
            box(tape, f"pin/fold{sg}", (GRIP[0], GRIP[1]+sg*5.0, 7.94),
                (11.56, 2.10, 8.45), category=PIN, mask=SLIDE | RAIL | HANDS, mu=.65)
        box(tape, "pin/fold/roof", (GRIP[0], GRIP[1], 13.26), (11.56, 9.3, 2.34),
            category=PIN, mask=SLIDE | RAIL | HANDS, mu=.65)
        box(tape, "pin/tape", (-14., -1.9, 2.53), (24., 7., .54),
            category=0, mask=HANDS)
        # Guide funnel. Its contact face, rather than the slider joint,
        # delivers all lateral input to the moving teeth.
        slider = body(zipper, "slider", (0., 0., 0.))
        add(slider, "joint", name="slider/travel", type="slide", axis="0 1 0",
            range=(0., LIMIT*.001), damping="1.68", frictionloss=".125",
            solreflimit=".0016 1")
        inertia(slider, .012, (-1., .5, 6.), (8., 6., 7.))
        opts = dict(category=SLIDE, mask=TEETH | PIN | HANDS, mu=.15)
        for i, (a, b) in enumerate(zip(CAM, CAM[1:])):
            v = np.subtract(b, a)
            theta = math.atan2(-v[0], v[1])
            x, y = np.add(a, b)*.5-.45*np.array([math.cos(theta), math.sin(theta)])
            box(slider, "slider/guide"+str(i), (x, y, 4.32),
                (.90, np.linalg.norm(v)+.07, 2.28), a=theta, **opts)
        box(slider, "slider/inner", (-.89, 7.16, 4.31), (.39, 4.25, 2.42),
            category=SLIDE, mask=PIN | HANDS, mu=.16)
        box(slider, "slider/top", (-1., 1.15, 6.37), (15., 15.8, 1.36), **opts)
        box(slider, "slider/pull", TAB, (11.4, 13.1, 7.60), **opts)

        pendant = body(slider, "pendant", (0., 6.17, 10.89))
        add(pendant, "joint", name="slider/pivot", type="hinge", axis="1 0 0",
            range="-.112 1.35", damping=".00016", armature=".0000002",
            solreflimit=".0015 1")
        inertia(pendant, .0025, (0., 13., 0.), (8.4, 3.2, 8.73))
        box(pendant, "pendant/lever", (0., 14.3, 0.), (8.16, 24.8, 1.93),
            category=SLIDE, mask=HANDS | PIN | TEETH, mu=.32)

        # Staggered stationary teeth and small transverse keeper ridges.
        for i, y in enumerate((*ROW, ROW[-1]+PITCH)):
            box(zipper, f"static/{i}", (1.77, y-PITCH*.5, 3.73), (4.86, 1.97, 2.14),
                category=KEEP, mask=TEETH | HANDS, mu=.18)
        tendons = add(root, "tendon")
        for i, y in enumerate(ROW):
            shape(zipper, "capsule", f"keeper/{i}", (-.78, y, 2.40), (.68, .92),
                  category=KEEP, mask=TEETH, mu=.11,
                  Q=np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]))
            tooth = body(zipper, f"tooth{i}", (OPEN_X, y, 3.57))
            add(tooth, "joint", name=f"link/{i}", type="slide", axis="1 0 0",
                range="-.035 .0053", damping=".08", armature=".00021",
                solreflimit=".0015 1")
            # The loose end elastically displaces the first part of the tape.
            # Pulling the slider alone cannot collect the separated first row.
            t = add(tendons, "fixed", name=f"cloth/{i}", stiffness="1.43", springlength="0")
            add(t, "joint", joint=f"link/{i}", coef=1.)
            if FLEX[i]:
                add(t, "joint", joint="tape/across", coef=-FLEX[i])
            add(tooth, "joint", name=f"spring/{i}", type="slide", axis="0 0 1",
                range="-.00011 .0010", stiffness="188", damping=".15",
                armature=".00022", solreflimit=".0015 1")
            inertia(tooth, .00037, (1.3, 0, 0), (.98, 1.9, 1.98))
            opt = dict(category=TEETH, mask=SLIDE | KEEP | HANDS, ref=.00142, mu=.14)
            box(tooth, f"root/{i}", (0., 0., .31), (1.92, 3.32, 2.23), **opt)
            box(tooth, f"neck/{i}", (1.83, 0., .36), (2.56, 1.28, .90), **opt)
            shape(tooth, "sphere", f"head/{i}", (3.42, 0., 0.), (.935,), **opt)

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
