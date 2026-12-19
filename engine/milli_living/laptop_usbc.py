"""USB-C PD connector on the MNT Reform motherboard 3.0.

Millimetres. Origin on the side plate. X points into the port, Y towards
the front edge and Z up. See power_assets/SOURCE.md for the mating datums.
"""

import math

import numpy as np

from .finger_contact import finger_bodies
from .laptop_power import CYL, FOOT, SILVER, LaptopPower, _contact
from .parts import DETAIL, HANDS, PART, add, body, box, cylinder, inertia, relative, yaw

BACK = 16.44 + 124.28072 - (118.89921 - 9.01 / 2 - 8.3132095)
HEIGHT = FOOT + 1.18 + 125.34052 + 3.553 / 2 - 116.80752
FACE = 1.0
DEPTH = FACE + 4.805
TIP = 6.65
GRIP = 24.0
CREAM = ".77 .75 .7 1"
RESIN = ".061 .061 .070 1"
SIGNS = (-1, 1)


def _shell(node, name, x0, x1, width, height, radius, wall, role):
    """Open, rounded rectangle. Tangent patches follow the four corner radii.

    width and height are outside dimensions. The straight faces meet the
    patches at their tangencies. No full, overlapping boxes in the mouth.
    """
    span = width / 2 - radius
    rise = height / 2 - radius
    x = (x0 + x1) * 0.5
    r = radius - wall / 2
    for sign in SIGNS:
        box(
            node,
            f"{name}/flat{sign}",
            (x, 0, sign * (rise + r)),
            (x1 - x0, 2 * span, wall),
            **_contact(role, 0.25),
        ).set("rgba", SILVER)
        if rise > 1e-6:
            box(
                node,
                f"{name}/side{sign}",
                (x, sign * (span + r), 0),
                (x1 - x0, wall, 2 * rise),
                **_contact(role, 0.25),
            ).set("rgba", SILVER)
    step = math.pi / 16
    for k in range(32):
        a = (k + 0.5) * step
        R = CYL @ yaw(a)
        p = np.array([x, math.copysign(span, math.cos(a)), math.copysign(rise, math.sin(a))])
        box(
            node,
            f"{name}/bend{k}",
            p + r * R[:, 0],
            (wall, 2 * radius * math.tan(step / 2), x1 - x0),
            Q=R,
            **_contact(role, 0.25),
        ).set("rgba", SILVER)


def _socket(pc):
    # STEPs have the chassis-side contact block 4.805 mm behind the mouth.
    _shell(pc, "J12", FACE, DEPTH, 8.94, 3.16, 1.25, 0.30, DETAIL)
    box(pc, "J12/base", (FACE + 4.2325, 0.0, 0.0), (1.145, 6.59, 1.2), **_contact(DETAIL, 0.3)).set(
        "rgba", RESIN
    )
    # The end face is 0.4 mm high before the chamfers in the HRO model.
    box(pc, "J12/edge", (FACE + 0.83, 0.0, 0.0), (0.1, 6.09, 0.4), **_contact(DETAIL, 0.27)).set(
        "rgba", RESIN
    )
    for sign in SIGNS:
        cylinder(
            pc,
            f"J12/rim{sign}",
            (FACE + 0.93, 0.0, 0.2 * sign),
            0.15,
            6.19,
            Q=np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]),
            **_contact(DETAIL, 0.23),
        ).set("rgba", RESIN)
    box(
        pc, "J12/tongue", (FACE + 2.295, 0.0, 0.0), (2.73, 6.39, 0.70), **_contact(DETAIL, 0.34)
    ).set("rgba", RESIN)


def _plug(w, scene):
    lead = body(w, "lead", scene.start, scene.heading, free=True)
    inertia(lead, 0.0039, (-7.8, 0.0, 0.0), (3.63, 8.2, 8.7))
    # Extruded stadium overmould, 19 x 12 x 7 mm, with a 5 mm relief.
    # Its flat is the lowest point. The cable trails freely behind it.
    box(lead, "lead/core", (-9.5, 0.0, 0.0), (19.0, 5.0, 7.0), **_contact(PART, 0.69)).set(
        "rgba", CREAM
    )
    for sign in SIGNS:
        cylinder(
            lead,
            f"lead/grip{sign}",
            (-9.5, sign * 2.5, 0.0),
            3.5,
            19.0,
            Q=CYL,
            **_contact(PART, 0.69),
        ).set("rgba", CREAM)
    cylinder(lead, "lead/sleeve", (-21.5, 0.0, 0.0), 2.9, 5.0, Q=CYL, **_contact(PART, 0.65)).set(
        "rgba", CREAM
    )
    _shell(lead, "plug", 0.0, TIP, 8.25, 2.4, 1.2, 0.25, PART)
    for sign in SIGNS:
        # The metal spring packs float inside the two moulded liners.
        box(
            lead,
            f"plug/lower{sign}",
            (1.52, 0, sign * 0.81),
            (3.04, 6.58, 0.28),
            **_contact(PART, 0.27),
        ).set("rgba", RESIN)
        # Stop short of the 1.145 mm deep tongue heel.
        box(
            lead,
            f"plug/upper{sign}",
            (4.28, 0, sign * 0.745),
            (2.16, 6.58, 0.41),
            **_contact(PART, 0.27),
        ).set("rgba", RESIN)
        box(
            lead,
            f"plug/lip{sign}",
            (5.875, 0, sign * 0.855),
            (1.03, 6.25, 0.19),
            **_contact(PART, 0.27),
        ).set("rgba", RESIN)
        pad = body(lead, f"plug/contact{sign}", (4.42, 0, sign * 0.591))
        add(
            pad,
            "joint",
            name=f"plug/travel{sign}",
            type="slide",
            axis=(0, 0, sign),
            range=(0.0, 0.000208),
            stiffness=3900.0,
            damping=0.36,
            armature=0.00044,
            solreflimit=(0.0015, 1.0),
        )
        inertia(pad, 0.00018, (0, 0, 0), (1.59, 0.34, 1.59))
        add(
            pad,
            "geom",
            type="capsule",
            name=f"plug/beam{sign}",
            fromto=(0.0, -0.00275, 0.0, 0.0, 0.00275, 0.0),
            size=0.000355,
            group=3,
            mass=0,
            contype=PART,
            conaffinity=DETAIL | HANDS,
            friction=(0.38, 0.00018, 0.00001),
            solref=(0.001, 1),
            solimp=(0.97, 0.999, 0.00009),
            rgba=SILVER,
        )
    return lead


class LaptopUSB(LaptopPower):
    category = "laptop_usbc"
    model = "reform-r3"
    version = "reform-r3-j12-v1"
    kind = "usb-c"
    connector = (8.25, 2.4, TIP)
    back, depth, height = BACK, DEPTH, HEIGHT
    aperture = (9.01 / 2, 3.553 / 2)
    grip, half_height = GRIP, 3.5
    socket = staticmethod(_socket)
    build_plug = staticmethod(_plug)
    instruction = (
        "拿起桌上的 USB-C 电源线，对准笔记本侧面的充电口插到底，松手。",
        "Pick up the USB-C cable, seat it in the laptop charging port and let go.",
    )

    def bind(self, m, d, arms):
        self.finger_bodies = finger_bodies(m, arms)
        self.plug = m.body("lead").id
        self.tongue = m.geom("J12/tongue").id
        self.contacts = [m.geom(f"plug/beam{s}").id for s in SIGNS]
        self.sensors = [m.joint(f"plug/travel{s}").qposadr[0] for s in SIGNS]
        self.pads = {i for arm in arms for i in arm.pads}
        self.table = m.geom("desk/top").id
        self.dofs = [m.body_jntadr[m.body(key).id] for key in ("notebook", "lead")]

    def measure(self, m, d, elapsed):
        p, R = relative(d, "notebook", "lead")
        tip = p + TIP * R[:, 0]
        tilt = math.degrees(math.acos(float(np.clip(R[0, 0], -1.0, 1.0))))
        # A Type-C plug is reversible. Either broad face may point up.
        roll = math.degrees(math.atan2(abs(R[2, 1]), abs(R[2, 2])))
        miss = float(np.linalg.norm(tip[1:]))
        compression = d.qpos[self.sensors] * 1000.0
        touched = set()
        conducting = set()
        held = resting = False
        for (a, b), (u, v) in zip(m.geom_bodyid[d.contact.geom], d.contact.geom):
            if self.plug in (a, b):
                other = a if b == self.plug else b
                held |= other in self.finger_bodies
                if other in self.pads:
                    touched.add(other)
                resting |= self.table in (u, v)
            if self.tongue in (u, v):
                conducting.add(u if v == self.tongue else v)
        spring = all(g in conducting for g in self.contacts)
        self.lifted |= bool(len(touched) >= 2 and not resting and d.xpos[self.plug, 2] > 0.006)
        self.entered |= bool(
            self.lifted
            and FACE + 0.1 < tip[0] < FACE + 2.9
            and miss < 0.39
            and tilt < 6.0
            and roll < 3.6
        )
        self.loaded |= bool(self.entered and spring and compression.min() > 0.023)
        self.damaged |= bool(compression.max() > 0.26)
        seated = bool(
            DEPTH - 0.34 < tip[0] < DEPTH + 0.11
            and miss < 0.15
            and tilt < 2.05
            and roll < 1.85
            and np.linalg.norm(p[1:]) < 0.19
            and spring
            and 0.021 < compression.min()
            and compression.max() < 0.23
        )
        settled = all(
            np.linalg.norm(d.qvel[k : k + 3]) < 0.011
            and np.linalg.norm(d.qvel[k + 3 : k + 6]) < 0.55
            for k in m.jnt_dofadr[self.dofs]
        )
        ok = self.lifted and seated and not held and not resting and settled
        self.hold = self.hold + elapsed if ok else 0.0
        return dict(
            success=bool(self.hold >= 0.25 and not self.damaged),
            lifted=self.lifted,
            entered=self.entered,
            loaded=self.loaded,
            seated=seated,
            released=not held,
            depth_mm=float(tip[0]),
            axis_error_mm=miss,
            tilt_deg=tilt,
            roll_deg=roll,
            compression_mm=compression.tolist(),
            spring_contact=spring,
            stable_s=self.hold,
            damaged=self.damaged,
        )
