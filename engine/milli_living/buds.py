"""AirPods Pro 2 USB-C desk task. All dimensions in mm until MJCF export."""
import math
import numpy as np

from .finger_contact import finger_bodies
from .parts import (add, body, box, cylinder, inertia, relative, table, shape, wrap,
                    azimuth, arc)
from .roster import DETAIL, FIXED, HANDS, PART, GUIDE, yaw, fmt, quat
from .buds_shape import (SIDES, CASE_W, CASE_D, CASE_H, DECK, HINGE, OPEN, WELL,
                         PITCH, STEM_X, BASE_Z, HEAD, FOOT, STEM, SKIRT, CUP,
                         SOCKET, tip_pose, circle_section, well_section, egg, mirror)
from .buds_load import ContactDynamics, profile as make_profile

# Stand, case, lid, pads and free earpieces use independent collision groups.
# The dock holds the case through a compliant six-axis bushing. Do not let
# the charged part fall through a rim or register a charging pad on plastic.
CASE = 64
TAB = 128
SHELL = dict(category=CASE, mask=HANDS | PART, mu=.29)
LID = dict(category=DETAIL, mask=PART | HANDS, mu=.34)
BUD = dict(category=PART, mask=FIXED | PART | HANDS | DETAIL | CASE | TAB, mu=.42)
SLIDE = dict(solreflimit=".0012 1", solimplimit=".978 .999 .00008")


def hull(root, link, name, vertices, *, mu=.38, ref=.0015, condim=4, category=PART,
         mask=FIXED | HANDS):
    v = np.array(vertices, dtype=float).reshape(-1, 3)*.001
    assets = root.find("asset")
    if assets is None:
        assets = add(root, "asset")
    add(assets, "mesh", name=name, vertex=fmt(v.ravel()), inertia="shell")
    return add(link, "geom", name=name, type="mesh", mesh=name, group=3, mass=0,
               contype=category, conaffinity=mask, condim=condim,
               friction=(mu, .00027, .000018), solref=(ref, 1.), solimp=(.96, .999, .00012))


def tunnel(root, link, key, rings, opts, thickness=1.08):
    """Convex facets around a through hole. No hull spans the empty centre."""
    for i, (lo, hi) in enumerate(zip(rings, rings[1:])):
        for j in range(len(lo)):
            k = (j+1) % len(lo)
            v = np.asarray([lo[j], lo[k], hi[k], hi[j]])
            t = np.cross(lo[k]-lo[j], [0., 0., 1.])
            t *= thickness/np.linalg.norm(t)
            hull(root, link, f"{key}/{i}-{j}", [v, v+t], **opts)


def deck(root, link, key, two, z, height, opts, origin=0.):
    """Bridge the curved openings to the rounded outer perimeter."""
    # Subdivide the deck into radial cells. Each ray intersects the stadium.
    for pts in two:
        sg = math.copysign(1., pts[0, 1])
        c = np.array([0., sg*14.9])
        outer = []
        r = CASE_D*.5-.045
        for x, y in pts[:, :2]:
            u = np.array([x-origin, y])-c
            v = u / np.linalg.norm(u)
            a = r/max(abs(v[0]), 1.e-12)
            if v[1]*sg < 0.:
                a = min(a, abs(c[1]/v[1]))
            if abs(c[1]+v[1]*a) > CASE_W*.5-r:
                b = c-[0., sg*(CASE_W*.5-r)]
                a = -v@b+math.sqrt((v@b)**2+r*r-b@b)
            outer.append([origin+c[0]+v[0]*a, c[1]+v[1]*a, z])
        for j in range(len(pts)):
            k = (j+1) % len(pts)
            v = np.array([pts[j], pts[k], outer[k], outer[j]])
            v[:, 2] = z
            hull(root, link, f"{key}/{sg:g}/{j}", [v, v+[0., 0., height]], **opts)


def cap_surface(root, lid):
    """Thin elliptical shell across the full outside arc, never a solid lid."""
    rim = 10.79
    depth = CASE_H-DECK-rim
    half = 60.47*.5-rim
    center = np.array([-HINGE, 0., depth])
    # The straight side band reaches the equator.
    for sign in (-1, 1):
        box(lid, f"lid/wall{sign}", (-HINGE+10.38*sign, 0., depth*.5),
            (.82, 2*half, depth), **LID)
        for i in range(10):
            a = sign*(i+.5)*math.pi/10
            box(lid, f"lid/return{sign}_{i}",
                (-HINGE+10.32*math.cos(a), sign*half+10.32*math.sin(a), depth*.5),
                (.76, 3.38, depth), a=a, **LID)
    # Each of the two round ends is tessellated independently of the
    # centre strip. The tip, inner cup and band remain disjoint surfaces.
    for i in range(40):
        a = math.pi*((i+.5)/40.-.5)
        n = np.array([math.sin(a), 0., math.cos(a)])
        Q = np.array([[math.cos(a),0.,math.sin(a)], [0.,1.,0.],
                      [-math.sin(a),0.,math.cos(a)]])
        shape(lid, "box", f"lid/arc{i}", center+n*(rim-.410),
              (rim*math.tan(math.pi/80), half, .40), Q=Q, **LID)
    for sg in (-1, 1):
        origin = center+[0., sg*half, 0.]
        for j in range(12):
            for i in range(6):
                v = []
                for u in (i, i+1):
                    a = u*math.pi/12
                    for t in (j, j+1):
                        b = t*math.pi/12
                        n = np.array([math.cos(b)*math.cos(a),
                                      sg*math.sin(b)*math.cos(a), math.sin(a)])
                        for thick in (0., .74):
                            v.append(origin+n*(rim-thick))
                hull(root, lid, f"lid/corner{sg}/{i}-{j}", v, **LID)


def appliance(root, case, cfg, *, bench=False):
    # Nominal USB-C case total 50.8 g, including moving lid and four tabs.
    if not bench:
        for j, axis in enumerate(np.eye(3)):
            add(case, "joint", name="stand/slide%d"%j, type="slide", axis=axis,
                stiffness=cfg["dock_N_m"], damping=24., range=(-.002, .002), **SLIDE)
        for j, axis in enumerate(np.eye(3)):
            add(case, "joint", name="stand/tilt%d"%j, pos=(0., 0., .008), type="hinge",
                axis=axis, stiffness=cfg["dock_Nm_rad"], damping=.008, range=(-.074, .074), **SLIDE)
    inertia(case, .0508-.0094-4*.000085, (0., 0., 15.3), (17., 10., 16.))
    # Lower case and terminal end stops, matching the recessed outer edge.
    box(case, "shell/base", (0., 0., 6.3), (17.4, 50., 7.60), **SHELL)
    box(case, "shell/center", (0., 0., 14.1), (18., 25.4, 12.), **SHELL)
    for s in (-1, 1):
        box(case, f"shell/face{s}", (s*9.08, 0., 17.), (3.37, 40., 12.45), **SHELL)
        cylinder(case, f"shell/corner{s}", (0., s*20., 6.92), 8.2, 5.8, **SHELL)
        box(case, f"shell/end{s}", (0., s*27.77, 17.), (10.6, 3.38, 14.), **SHELL)
    wells = []
    for k, sg in SIDES:
        rings = [well_section(row, sg, 8)+[0., 0., WELL] for row in SOCKET]
        tunnel(root, case, k+"/well", rings, SHELL, 1.22)
        wells.append(rings[-1])
        for j, side in enumerate((-1., 1.)):
            n = f"spring_{k}{j}"
            pin = body(case, n, (STEM_X+side*3.228, sg*PITCH, WELL+.88))
            add(pin, "joint", name=n+"/slide", type="slide", axis=(side, 0., 0.),
                range=(0., .0008), stiffness=cfg["tab_N_m"], damping=cfg["tab_Ns_m"],
                springref=-cfg["tab_preload_mm"]*.001, **SLIDE)
            inertia(pin, .000085, (.09*side, 0., -.52), (.61, .71, .57))
            # Rolled edge of a leaf spring. Only metal-on-tab counts.
            shape(pin, "capsule", n+"/contact", (0., 0., 0.), (.34, .45),
                  Q=np.array([[1,0,0],[0,0,1],[0,-1,0]]),
                  category=TAB, mask=PART, ref=.00105, mu=cfg["tab_mu"], spin=.000015)
    deck(root, case, "deck", wells, DECK, -.94, SHELL)
    lid = body(case, "lid", (HINGE, 0., DECK))
    add(lid, "joint", name="lid/hinge", type="hinge", axis="0 1 0", range=(0., OPEN),
        damping=cfg["hinge_viscous_mNms"]*.001, **SLIDE)
    inertia(lid, .0094, (-9.75, 0., 6.29), (16.8, 8.1, 17.32))
    # Winding must be positive in XY for every tunnel ring.
    cups = []
    for k, sg in SIDES:
        rings = [well_section(row, sg, 8)-[HINGE, 0., 0.] for row in CUP]
        tunnel(root, lid, k+"/cup", rings, LID, 1.04)
        cups.append(rings[0])
    deck(root, lid, "lid", cups, 0., .91, LID, -HINGE)
    cap_surface(root, lid)


def earpiece(root, bud, k, sg, cfg):
    # A 5.3 g assembly including an axial, spring-mounted silicone tip.
    inertia(bud, .00509, (1.08, -sg*2.47, 18.56), (7.57, 7.02, 5.08))
    for label, rows, count in (("terminal", FOOT, 36), ("stem", STEM[:4], 28),
                               ("elbow", STEM[3:5], 28), ("cowl", STEM[4:], 28),
                               ("housing", egg(22), 36)):
        opts = {**BUD, "mu": cfg["tab_mu"]} if label == "terminal" else BUD
        hull(root, bud, k+"/"+label, [circle_section(r, sg, count) for r in rows], **opts)
    t, Q = tip_pose(sg)
    cylinder(bud, k+"/nozzle", t+Q[:, 2]*.34, 3.74, 4.22, Q=Q, **BUD)
    tip = body(bud, "tip_"+k, t)
    tip.set("quat", quat(Q))
    add(tip, "joint", name=k+"/flex", type="slide", axis=(0, 0, -1),
        stiffness=cfg["tip_N_m"], damping=cfg["tip_Ns_m"], range=(-.0001, .00185), **SLIDE)
    inertia(tip, .00021, (0, 0, 3.74), (3.88, 4.1, 4.75))
    # Convex envelope for the outer silicone dome. No collision on the tiny
    # sound bore is required for this task. No hidden grasp handles.
    rows = [(z, 0., 0., r, r*.9) for r, z in SKIRT[:12]]
    hull(root, tip, k+"/rubber", [circle_section(row, 1, 24) for row in rows],
         **{**BUD, "mu": .88, "ref": .0036})


def furnishings(w):
    table(w)
    box(w, "tray", (580, 155, 15), (138, 222, 30))
    box(w, "device", (521, -141, 4.5), (79, 162, 9), a=.13)
    box(w, "phone/cameras", (527., -86., 11.3), (45., 45., 5.6), a=.13)
    cylinder(w, "lamp", (632., -319., 9.), 75., 18.)
    cylinder(w, "lamp/stand", (632., -319., 149.), 6.6, 272.)
    box(w, "books", (673., -17., 18.), (124., 190., 36.))


class Buds:
    category = "buds"
    revision = "ap2-usbc-1"
    seconds = 22.
    instruction = ("把两只 AirPods Pro 分别放入对应槽，确认金属触点接合，合盖并撤手。",
                   "Return both AirPods Pro to their matching wells, engage both pairs of contacts, close the lid and withdraw.")

    def __init__(self, seed, contact_profile=None):
        self.seed = int(seed)
        self.cfg = make_profile(contact_profile)
        rng = np.random.default_rng(seed)
        self.angle = float(rng.uniform(-.205, .205))
        self.center = np.array([rng.uniform(339., 362.), rng.uniform(-25., 25.), BASE_Z])
        self.src, self.heading, self.dst = {}, {}, {}
        self.layout = dict(base=self.center.tolist(), angle=self.angle, pitch=PITCH,
                           hinge=HINGE, height=DECK, well=WELL, variant=int(rng.integers(3)),
                           revision=self.revision, contact=self.cfg)
        for side, sign in SIDES:
            self.src[side] = np.array([rng.uniform(346., 382.), sign*rng.uniform(85., 139.), 2.41])
            self.heading[side] = float(rng.uniform(-.46, .46))
            self.dst[side] = self.center+yaw(self.angle) @ np.array([STEM_X, sign*PITCH, WELL])
            self.layout[side] = dict(source=self.src[side].tolist(), yaw=self.heading[side])
        self.captured = {k: False for k, _ in SIDES}
        self.pinch = {k: 0. for k, _ in SIDES}
        self.dwell = 0.

    def assemble(self, root):
        w = root.find("worldbody")
        furnishings(w)
        dock = body(w, "dock", self.center-[0., 0., BASE_Z], self.angle)
        box(dock, "stand/mat", (0, 0, 1.5), (39., 74., 3.))
        for j in (-1, 1):
            box(dock, f"stand/side{j}", (j*13.65, 0., 7.), (5.4, 47., 11.))
            box(dock, f"stand/end{j}", (0., j*31.52, 7.), (13., 3.18, 11.))
        case = body(w, "case", self.center, self.angle)
        appliance(root, case, self.cfg)
        for k, sg in SIDES:
            # Removable silicone cleaning rests hold each stem upright solely
            # by contact, with a circular bore open to the fingers.
            rest = body(w, "rest_"+k, self.src[k]-[0, 0, 2.41], self.heading[k])
            cylinder(rest, k+"/rest", (0., 0., 1.20), 13., 2.40, mu=.7)
            arc(rest, k+"/bore", 3.61, 9.32, 2.4, 13.55, step=18., mu=.41)
            bud = body(w, "bud_"+k, self.src[k], self.heading[k], free=True)
            earpiece(root, bud, k, sg, self.cfg)

    def initial(self, m, d):
        d.joint("lid/hinge").qpos[0] = OPEN-.001

    def bind(self, m, d, arms):
        self.finger_bodies = finger_bodies(m, arms)
        self.hands = [set(a.pads) for a in arms]
        self.tips = [a.tcp for a in arms]
        self.targets = {k: m.body("bud_"+k).id for k, _ in SIDES}
        self.lid_id = m.body("lid").id
        self.physics = ContactDynamics(m, self.cfg)

    def measure(self, m, d, elapsed):
        result = {}
        touched = {k: set() for k in self.targets}
        physics = self.physics
        lid_contact = False
        for a, b in m.geom_bodyid[d.contact.geom]:
            for i, (k, _) in enumerate(SIDES):
                if a == self.targets[k] or a == physics.tips[i]:
                    touched[k].add(int(b))
                if b == self.targets[k] or b == physics.tips[i]:
                    touched[k].add(int(a))
            if self.lid_id in (a, b):
                lid_contact |= a in self.finger_bodies or b in self.finger_bodies
        for i, (k, sg) in enumerate(SIDES):
            p, Q = relative(d, "case", "bud_"+k)
            z = float(p[2]-WELL)
            if any(hand <= touched[k] for hand in self.hands):
                self.pinch[k] += elapsed
                if self.pinch[k] >= .008 and 1000*d.xpos[self.targets[k], 2] > self.src[k][2]+8.:
                    self.captured[k] = True
            else:
                self.pinch[k] = 0.
            radial = float(np.linalg.norm(p[:2]-[STEM_X, sg*PITCH]))
            pins = (1000*d.qpos[physics.tabq[i]]).tolist()
            loads = physics.band_N[i].tolist()
            contact = min(loads) > .005 and set(physics.tabs[i]) <= touched[k]
            tilt = math.degrees(math.acos(float(np.clip(Q[2, 2], -1., 1.))))
            seated = (self.captured[k] and radial < .65 and abs(z) < .24
                      and abs(wrap(azimuth(Q))) < 12. and tilt < 4.
                      and min(pins) > .025 and contact)
            u = 9+17*i
            result[k] = dict(lifted=self.captured[k], engaged=bool(seated),
                             pins_mm=pins, tabs_N=loads, both_pins_touch=bool(contact),
                             xy_mm=radial, z_mm=z, yaw_deg=azimuth(Q), tilt_deg=tilt,
                             tip_mm=float(d.qpos[physics.fq[i]]*1000),
                             pull_N=float(physics.last[u+2]))
        angle = math.degrees(float(d.joint("lid/hinge").qpos[0]))
        away = (not lid_contact and all(self.finger_bodies.isdisjoint(ts) for ts in touched.values())
                and min(np.linalg.norm(d.site_xpos[s]-d.xpos[physics.case])
                        for s in self.tips) > .085)
        shut = abs(angle) < 1.5 and abs(d.joint("lid/hinge").qvel[0]) < .04
        loads = physics.envelope()
        ready = loads["valid"] and all(result[k]["engaged"] for k, _ in SIDES) and away and shut
        self.dwell = self.dwell+elapsed if ready else 0.
        result.update(success=bool(self.dwell >= .15), lid_deg=angle, lid_closed=bool(shut),
                      released=bool(away), stable_s=self.dwell, contact_profile=self.cfg["source"],
                      load_guard=loads)
        return result

    def review(self):
        c = self.center*.001+[.005, -.009, .017]
        return c+[-.256, -.045, .191], c, 34.
