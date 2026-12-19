"""MNT Reform R2, 5.5/2.1 mm coaxial connector. See power_assets/SOURCE.md.

Local datum is the opening in the I/O panel. +X into the socket, +Y towards
the front lip of the notebook, +Z up. All drawing dimensions are mm.
"""

import math

import numpy as np

from .finger_contact import finger_bodies
from .parts import add, body, box, cylinder, inertia, relative, table
from .roster import DETAIL, FIXED, HANDS, PART, yaw

WIDTH, LENGTH, BASE = 290.0, 205.52, 29.0
FOOT, COVER = 3.5, 13.393
# Distance along the side panel and height of the J1 rectangular cutout.
BACK = 16.44 + 17.74
HEIGHT = FOOT + 1.18 + (11.685 - 10.922) / 2 + 6.604
PORT_HALF = 3.175
PIN = 0.9652
DEPTH = 9.255
TIP, OUTER, INNER = 11.0, 2.75, 1.05
CABLE, STEP, SEGMENTS = 64, 24.0, 43
SILVER = ".54 .55 .58 1"
BLACK = ".037 .039 .042 1"
WIRE = ".022 .024 .027 1"
CASE = ".068 .071 .079 1"
CYL = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])


def clear_display(port, angle, opening, back):
    """Separate the projected screen and the union of idle wrists in mm.

    The base is below every pad. The tall display can meet the forearm
    even when all four feet and the low edge of the lid are clear.
    """
    axes = yaw(angle)[:2, :2]
    depth = LENGTH * abs(math.cos(opening))
    center = port[:2] + axes @ np.array([WIDTH / 2, 6.0 - back - depth / 2])
    half = np.array([WIDTH / 2, (depth + COVER) / 2])
    # At screen height: right Piper link6 reaches x=395, y=-102,
    # the dual unit reaches x=399. Include settling and a clearance band.
    for low, high in ((-314.0, -95.0), (120.0, 314.0)):
        size = np.array([135.0, (high - low) / 2])
        delta = center - [270.0, (low + high) / 2]
        if np.any(np.abs(delta) > size + np.abs(axes) @ half):
            continue
        if np.any(np.abs(delta @ axes) > half + size @ np.abs(axes)):
            continue
        return False
    return True


def _contact(role, mu=0.42):
    mask = FIXED | HANDS | (PART | CABLE if role == DETAIL else DETAIL)
    return dict(category=role, mask=mask, mu=mu, ref=0.0015, condim=4)


def _ring(parent, label, x0, x1, inner, outer, role, color, n=28):
    """An actual hole through the barrel and socket, built from tangent facets."""
    for i in range(n):
        t = 2 * math.pi * i / n
        R = CYL @ yaw(t)
        p = R @ np.array([0.5 * (inner + outer), 0.0, 0.5 * (x0 + x1)])
        span = 2 * outer * math.tan(math.pi / n)
        box(
            parent, f"{label}/{i}", p, (outer - inner, span, x1 - x0), Q=R, **_contact(role, 0.31)
        ).set("rgba", color)


def _chassis(w, scene):
    back, depth = scene.back, scene.depth
    y, z = scene.aperture
    pc = body(w, "notebook", scene.port, scene.angle, free=True)
    cy = LENGTH / 2 - back
    z0 = FOOT - scene.height
    inertia(pc, 1.9, (WIDTH / 2, cy - 31.0, z0 + 43.0), (89.0, 104.0, 115.0))

    def case(part, x0, x1, y0, y1, b, t):
        center = ((x0 + x1) / 2, (y0 + y1) / 2, (b + t) / 2)
        box(pc, "notebook/" + part, center, (x1 - x0, y1 - y0, t - b), **_contact(DETAIL)).set(
            "rgba", CASE
        )

    a, b = -back, LENGTH - back
    # The four edges of the physical cutout are hard stops.
    case("pan", depth, WIDTH, a, b, z0, z0 + BASE)
    case("back", 0, depth, a, -y, z0, z0 + BASE)
    case("front", 0, depth, y, b, z0, z0 + BASE)
    case("top", 0, depth, -y, y, z, z0 + BASE)
    case("bottom", 0, depth, -y, y, z0, -z)
    # The friction hinge holds the working angle. The entire computer moves.
    slope = scene.opening
    c, s = math.cos(slope), math.sin(slope)
    R = np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    pivot = np.array([WIDTH / 2, a + 6.0, z0 + BASE + 1.0])
    box(
        pc,
        "notebook/lid",
        pivot + R[:, 1] * LENGTH / 2,
        (WIDTH, LENGTH, COVER),
        Q=R,
        **_contact(DETAIL),
    ).set("rgba", CASE)
    case("keyfield", 8.0, WIDTH - 8.0, a + 19.0, a + 124.0, z0 + BASE, z0 + BASE + 3.5)
    for x in (14.0, WIDTH - 14.0):
        for y in (a + 13.0, b - 13.0):
            cylinder(
                pc,
                f"foot/{int(x)}/{int(y)}",
                (x, y, z0 - FOOT / 2),
                6.35,
                FOOT,
                **_contact(DETAIL, 0.76),
            ).set("rgba", BLACK)
    return pc


def _barrel_socket(pc):
    _ring(pc, "jack/throat", 0.0, DEPTH, PORT_HALF, 5.0, DETAIL, BLACK)
    cylinder(
        pc,
        "jack/center",
        ((1.762 + DEPTH) * 0.5, 0.0, 0.0),
        PIN,
        DEPTH - 1.762,
        Q=CYL,
        **_contact(DETAIL, 0.27),
    ).set("rgba", SILVER)
    # Local compliance of the J1 leaf contact. The carriage only moves in Z
    # inside the jack. It never controls insertion depth or the plug pose.
    tongue = body(pc, "jack/leaf", (6.3, 0.0, -3.235))
    add(
        tongue,
        "joint",
        name="jack/deflect",
        type="slide",
        axis=(0, 0, -1),
        range=(0.0, 0.00072),
        stiffness=1850.0,
        damping=0.48,
        armature=0.00022,
        solreflimit=(0.0015, 1.0),
    )
    inertia(tongue, 0.00045, (0, 0, 0), (1.1, 1.05, 1.1))
    add(
        tongue,
        "geom",
        type="capsule",
        name="jack/spring",
        fromto=(0.0, -0.00087, 0.0, 0.0, 0.00087, 0.0),
        size=0.00078,
        group=3,
        mass=0,
        contype=DETAIL,
        conaffinity=PART | HANDS,
        friction=(0.52, 0.00018, 0.00001),
        solref=(0.001, 1),
        solimp=(0.97, 0.999, 0.00009),
        rgba=SILVER,
    )


def _barrel_plug(w, scene):
    plug = body(w, "lead", scene.start, scene.heading, free=True)
    inertia(plug, 0.0052, (-8.0, 0.0, 0.0), (3.4, 10.8, 10.9))
    _ring(plug, "barrel/sleeve", 0.0, 9.0, INNER, OUTER, PART, SILVER)
    _ring(plug, "barrel/nose", 9.0, TIP, INNER, OUTER, PART, BLACK)
    # Grip envelope approximates two joined tapers. No additional contact
    # shape is placed under the plug. The 10 mm shoulder supports its weight.
    for i, (u, v, diam) in enumerate(
        (
            (-28.0, -23.0, 7.4),
            (-23.0, -17.0, 8.4),
            (-17.0, -12.0, 9.4),
            (-12.0, -8.0, 10.0),
            (-8.0, -4.0, 9.2),
            (-4.0, 0.0, 8.4),
        )
    ):
        cylinder(
            plug,
            f"lead/grip{i}",
            ((u + v) * 0.5, 0, 0),
            diam * 0.5,
            v - u,
            Q=CYL,
            **_contact(PART, 0.72),
        ).set("rgba", WIRE)
    return plug


def _lead(plug, scene):
    parent = plug
    for i, bend in enumerate(scene.route):
        link = body(parent, f"flex/{i}", (-scene.grip if i == 0 else -STEP, 0, 0), bend)
        for axis, tag in (((0, 0, 1), "yaw"), ((0, 1, 0), "bend")):
            add(
                link,
                "joint",
                name=f"flex/{i}/{tag}",
                type="hinge",
                axis=axis,
                range=(-1.32, 1.32),
                stiffness=0.0023,
                damping=0.000075,
                armature=0.00000032,
                solreflimit=(0.002, 1),
            )
        inertia(link, 0.00058, (-STEP / 2, 0, 0), (1.42, 7.0, 7.0))
        add(
            link,
            "geom",
            type="capsule",
            name=f"flex/{i}/jacket",
            size=0.002,
            fromto=(0, 0, 0, -STEP * 0.001, 0, 0),
            mass=0,
            group=3,
            contype=CABLE,
            conaffinity=DETAIL | FIXED | HANDS | CABLE,
            friction=(0.38, 0.00012, 0.00001),
            solref=(0.003, 1.0),
            rgba=WIRE,
        )
        parent = link


class LaptopPower:
    category = "laptop_power"
    model = "reform-r2"
    version = "reform-r2-p1j-v2"
    kind = "barrel"
    connector = (OUTER * 2, INNER * 2, TIP)
    back, depth, height = BACK, DEPTH, HEIGHT
    aperture = (5.0, 5.0)
    grip, half_height = 28.0, 5.0
    socket = staticmethod(_barrel_socket)
    build_plug = staticmethod(_barrel_plug)
    seconds = 48.0
    instruction = (
        "拿起桌上的圆头电源线，插入笔记本侧面的电源口，插稳后松手。",
        "Pick up the barrel plug, seat it in the laptop power jack and let go.",
    )

    def __init__(self, seed):
        rng = np.random.default_rng(seed)
        self.seed = int(seed)
        for _ in range(128):
            self.angle = float(rng.uniform(-0.48, 0.51))
            self.opening = math.radians(rng.uniform(99.0, 111.0))
            rear = self.back + LENGTH * abs(math.cos(self.opening)) + COVER * 0.5
            extent = WIDTH * math.cos(self.angle) + max(
                rear * math.sin(self.angle), (self.back - LENGTH) * math.sin(self.angle)
            )
            self.port = np.r_[
                rng.uniform([390.0, -159.0], [min(468.0, 752.0 - extent), 62.0]), self.height + 0.03
            ]
            if clear_display(self.port, self.angle, self.opening, self.back):
                break
        else:
            raise ValueError("could not place an open laptop clear of the idle wrists")
        # Draw a relaxed curve on the open portion of the desk. Reject any
        # initial intersection, including at the far end of the flexible lead.
        for _ in range(700):
            self.start = np.r_[
                rng.uniform([328.0, -180.0], [435.0, 180.0]), self.half_height + 0.04
            ]
            self.heading = rng.choice((-1.0, 1.0)) * rng.uniform(0.71, 2.36)
            s = rng.uniform(0.0, 2 * math.pi)
            # Let the lead turn gently towards a side of the desk, leaving
            # its free end a short way beyond the edge. It has no anchor.
            axis = math.copysign(math.pi / 2, self.heading)
            mean = axis + (self.heading - axis) * np.exp(-np.arange(1, SEGMENTS + 1) * 0.137)
            turns = 0.31 * np.sin(np.arange(SEGMENTS) * 0.47 + s) + rng.normal(0.0, 0.037, SEGMENTS)
            self.route = np.diff(np.r_[self.heading, mean + turns])
            alpha = self.heading + np.cumsum(self.route)
            xy = self.start[:2] - self.grip * np.array(
                [math.cos(self.heading), math.sin(self.heading)]
            )
            chain = xy - STEP * np.cumsum(np.column_stack((np.cos(alpha), np.sin(alpha))), axis=0)
            end = np.flatnonzero(np.abs(chain[:, 1]) >= rng.uniform(683.0, 721.0))
            if not end.size:
                continue
            self.route = self.route[: end[0] + 1]
            chain = chain[: len(self.route)]
            line = np.vstack((self.start[:2], xy, chain))
            local = (line - self.port[:2]) @ yaw(self.angle)[:2, :2]
            if (
                min(xy[0], self.start[0] + self.connector[-1] * math.cos(self.heading)) > 316.0
                and np.min(line[:, 0]) > 131
                and np.max(line[:, 0]) < 717
                and 676.0 < abs(line[-1, 1]) < 745.0
                and np.linalg.norm(local[0]) > 84
                and np.all(
                    (local[:, 0] < -26)
                    | (local[:, 1] < -rear - 26)
                    | (local[:, 1] > LENGTH - self.back + 26)
                )
            ):
                break
        else:
            raise ValueError("could not place a loose power cord on the desk")
        self.layout = dict(
            version=self.version,
            port_mm=self.port.tolist(),
            laptop_yaw=self.angle,
            lid_rad=self.opening,
            plug_mm=self.start.tolist(),
            plug_yaw=float(self.heading),
            lead_bends=self.route.tolist(),
            connector_mm=list(self.connector),
            kind=self.kind,
        )
        self.lifted = self.entered = self.loaded = self.damaged = False
        self.hold = 0.0

    def assemble(self, root):
        w = root.find("worldbody")
        table(w)
        self.socket(_chassis(w, self))
        _lead(self.build_plug(w, self), self)

    def bind(self, m, d, arms):
        self.finger_bodies = finger_bodies(m, arms)
        self.plug = m.body("lead").id
        self.jack = m.body("jack/leaf").id
        self.pads = {i for arm in arms for i in arm.pads}
        self.table = m.geom("desk/top").id
        self.sensor = m.joint("jack/deflect").qposadr[0]
        self.dofs = [m.body_jntadr[m.body(key).id] for key in ("notebook", "lead")]

    def measure(self, m, d, elapsed):
        p, R = relative(d, "notebook", "lead")
        tip = p + TIP * R[:, 0]
        tilt = math.degrees(math.acos(float(np.clip(R[0, 0], -1.0, 1.0))))
        miss = float(np.linalg.norm(tip[1:]))
        compression = 1000.0 * float(d.qpos[self.sensor])
        touch = held = spring = resting = False
        for (a, b), (u, v) in zip(m.geom_bodyid[d.contact.geom], d.contact.geom):
            if a != self.plug and b != self.plug:
                continue
            other = a if b == self.plug else b
            touch |= other in self.pads
            held |= other in self.finger_bodies
            spring |= other == self.jack
            resting |= self.table in (u, v)
        self.lifted |= bool(touch and not resting and d.xpos[self.plug, 2] > 0.007)
        self.entered |= bool(self.lifted and 1.0 < tip[0] < 6.5 and miss < 0.65 and tilt < 8.0)
        self.loaded |= bool(self.entered and spring and compression > 0.08)
        self.damaged |= bool(compression > 0.91)
        seated = bool(
            8.2 < tip[0] < DEPTH + 0.13
            and miss < 0.22
            and tilt < 2.6
            and np.linalg.norm(p[1:]) < 0.3
            and spring
            and 0.065 < compression < 0.75
        )
        settled = all(
            np.linalg.norm(d.qvel[k : k + 3]) < 0.011
            and np.linalg.norm(d.qvel[k + 3 : k + 6]) < 0.55
            for k in m.jnt_dofadr[self.dofs]
        )
        ok = self.loaded and seated and not held and not resting and not self.damaged and settled
        self.hold = self.hold + elapsed if ok else 0.0
        return dict(
            success=bool(self.hold >= 0.25),
            lifted=self.lifted,
            entered=self.entered,
            loaded=self.loaded,
            seated=seated,
            released=not held,
            depth_mm=float(tip[0]),
            axis_error_mm=miss,
            tilt_deg=tilt,
            compression_mm=compression,
            spring_contact=bool(spring),
            stable_s=self.hold,
            damaged=self.damaged,
        )
