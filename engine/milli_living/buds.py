"""Two keyed wireless earpieces, four independently sprung contacts and a real lid."""
import math
import numpy as np

from .parts import (add, body, box, cylinder, inertia, relative, table, shape, wrap, azimuth)
from .roster import DETAIL, FIXED, HANDS, PART, yaw

SIDES = (("L", 1), ("R", -1))
DECK, WELL, PITCH = 20., 9., 17.
HINGE = 22.6
OPEN = 1.885


class Buds:
    category = "buds"
    instruction = ("将两只无线耳机放回各自的充电槽，确认四个触点受压，合上盒盖并撤手。",
                   "Seat each earpiece in its charging well, engage all four spring contacts and close the lid.")
    seconds = 22.

    def __init__(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(seed)
        self.angle = float(rng.uniform(-.205, .205))
        self.center = np.array([rng.uniform(339., 362.), rng.uniform(-25., 25.), 0.])
        self.src = {}
        self.heading = {}
        self.dst = {}
        self.layout = dict(base=self.center.tolist(), angle=self.angle, pitch=PITCH,
                           hinge=HINGE, height=DECK, well=WELL, variant=int(rng.integers(3)))
        for side, sign in SIDES:
            self.src[side] = np.array([rng.uniform(346., 382.), sign*rng.uniform(85., 139.), .02])
            self.heading[side] = float(rng.uniform(-.46, .46))
            self.dst[side] = self.center+yaw(self.angle) @ np.array([-3., sign*PITCH, WELL])
            self.layout[side] = dict(source=self.src[side].tolist(), yaw=self.heading[side])
        self.captured = {k: False for k, _ in SIDES}
        self.dwell = 0.

    def assemble(self, root):
        w = root.find("worldbody")
        table(w)
        box(w, "tray", (580, 155, 15), (138, 222, 30))
        box(w, "device", (521, -141, 4.5), (79, 162, 9), a=.13)
        box(w, "phone/cameras", (527., -86., 11.3), (45., 45., 5.6), a=.13)
        cylinder(w, "lamp", (632., -319., 9.), 75., 18.)
        cylinder(w, "lamp/stand", (632., -319., 149.), 6.6, 272.)
        box(w, "books", (673., -17., 18.), (124., 190., 36.))
        case = body(w, "case", self.center, self.angle)
        box(case, "case/shell", (0., 0., 4.5), (44., 78., 9.))
        box(case, "case/heel", (13.8, 0., 14.5), (16.4, 78., 11.))
        box(case, "case/lip", (-16.8, 0., 14.5), (10.4, 78., 11.))
        box(case, "case/bridge", (-3., 0., 14.5), (17.4, 18., 11.))
        for k, sign in SIDES:
            y = sign*PITCH
            # A mirrored keyway. An earpiece which has simply been swapped will
            # hit the wrong wall before it can compress both contacts.
            box(case, k+"/outside", (-3., sign*34., 14.5), (17.4, 10., 11.))
            box(case, k+"/guide-a", (-7.05, sign*27., 14.5), (9.10, 4., 11.))
            box(case, k+"/guide-b", (3.85, sign*27., 14.5), (3.70, 4., 11.))
            for index, (sx, sy) in enumerate(((-1., -1.), (1., -1.), (-1., 1.), (1., 1.))):
                if sx > 0 and sy == sign:
                    continue
                box(case, f"{k}/corner{index}", (-3.+sx*6.73, y+sy*6.73, 14.5),
                    (2.53, 5.32, 11.), a=math.atan2(sy, sx))
            for j, x in enumerate((-3., 3.)):
                n = f"spring_{k}{j}"
                pin = body(case, n, (-3.+x, y, WELL))
                add(pin, "joint", name=n+"/slide", type="slide", axis="0 0 1",
                    range="-.001 0", stiffness="22", springref=".00023", damping=".22",
                    solreflimit=".0015 1")
                inertia(pin, .00048, (0., 0., -.7), (1., 1., .59))
                cylinder(pin, n+"/contact", (0., 0., -.30), .78, 2.14, category=0,
                         mask=PART, ref=.0014, mu=.19)
            bud = body(w, "bud_"+k, self.src[k], self.heading[k], free=True)
            inertia(bud, .0079, (0., 0., 12.), (6.7, 6.7, 5.8))
            opts = dict(category=PART, mask=FIXED | PART | HANDS | DETAIL, mu=.52)
            cylinder(bud, k+"/stem", (0., 0., 5.73), 7.13, 11.46, **opts)
            box(bud, k+"/key", (2.76, sign*7.77, 6.95), (3.48, 3.98, 8.5), **opts)
            cylinder(bud, k+"/grip", (0., 0., 16.35), 9.55, 9.84, **opts)
            shape(bud, "ellipsoid", k+"/tip", (-7.5, 0., 15.7), (6.65, 5.4, 4.7), **opts)
        lid = body(case, "lid", (HINGE, 0., DECK))
        add(lid, "joint", name="lid/hinge", type="hinge", axis="0 1 0", range=(0., OPEN),
            damping=".00145", armature=".000003", frictionloss=".00014",
            solreflimit=".0015 1", solimplimit=".993 .999 .00008")
        inertia(lid, .018, (-21., 0., 10.), (22., 14., 25.))
        options = dict(category=DETAIL, mask=PART | HANDS, ref=.002)
        box(lid, "lid/roof", (-22.4, 0., 13.14), (43.5, 77.8, 3.), **options)
        box(lid, "lid/front", (-43.6, 0., 6.2), (2., 76., 12.1), **options)
        box(lid, "lid/spine", (-1.6, 0., 6.2), (2.5, 76., 12.1), **options)
        for j in (-1, 1):
            box(lid, f"lid/side{j}", (-22.4, j*37.2, 6.2), (43., 3., 12.1), **options)

    def initial(self, m, d):
        d.joint("lid/hinge").qpos[0] = OPEN-.001

    def bind(self, m, d, arms):
        self.hands = [set(a.pads) for a in arms]
        self.tips = [a.tcp for a in arms]
        self.targets = {k: m.body("bud_"+k).id for k, _ in SIDES}
        self.pins = {k: [m.body(f"spring_{k}{i}").id for i in range(2)] for k, _ in SIDES}
        self.lid_id = m.body("lid").id

    def measure(self, m, d, elapsed):
        result = {}
        touched = {k: set() for k in self.targets}
        lid_contact = False
        for a, b in m.geom_bodyid[d.contact.geom]:
            for k, i in self.targets.items():
                if a == i:
                    touched[k].add(int(b))
                if b == i:
                    touched[k].add(int(a))
            if self.lid_id in (a, b):
                lid_contact |= any(bool({a, b} & t) for t in self.hands)
        for k, sg in SIDES:
            p, Q = relative(d, "case", "bud_"+k)
            z = p[2]-WELL
            if any(t <= touched[k] for t in self.hands) and z > 18.:
                self.captured[k] = True
            radial = float(np.linalg.norm(p[:2]-[-3., sg*PITCH]))
            pins = [-1000*float(d.joint(f"spring_{k}{j}/slide").qpos[0]) for j in range(2)]
            in_contact = bool(set(self.pins[k]) <= touched[k])
            seated = (self.captured[k] and radial < .84 and abs(z) < .35 and
                      abs(wrap(azimuth(Q))) < 7. and Q[2, 2] > .998 and
                      min(pins) > .49 and in_contact)
            result[k] = dict(lifted=self.captured[k], engaged=bool(seated),
                             pins_mm=pins, both_pins_touch=in_contact, xy_mm=radial,
                             z_mm=float(z), yaw_deg=azimuth(Q))
        angle = math.degrees(float(d.joint("lid/hinge").qpos[0]))
        away = not lid_contact and min(np.linalg.norm(d.site_xpos[s]-self.center*.001)
                                       for s in self.tips) > .085
        shut = abs(angle) < 1.5 and abs(d.joint("lid/hinge").qvel[0]) < .04
        ready = all(result[k]["engaged"] for k, _ in SIDES) and away and shut
        self.dwell = self.dwell+elapsed if ready else 0.
        result.update(success=bool(self.dwell >= .15), lid_deg=angle,
                      released=bool(away), stable_s=self.dwell)
        return result

    def review(self):
        c = self.center*.001+[.005, -.009, .016]
        return c+[-.196, -.105, .261], c, 32.
