"""Parker Jotter study with an ISO 12757-1 G2 refill. Millimetres.

A is the writing point. +X points towards the push button. Barrel and refill
coordinates start at their writing ends. The button half starts at its joint
plane. The threaded coupling is a replaceable engineering hypothesis.
"""

import numpy as np

from .modelkit import (
    I,
    Kit,
    ellipse,
    extrusion,
    joined,
    loft,
    logtube,
    rot,
    turn,
    xyz,
)

JOINT = 72.0
PITCH = 0.85
THREAD_LENGTH = 3.4
POINT = 1.27
EXIT = 1.38
ROD = 1.20
TAIL = 98.1
SHOULDER = 23.2
LOWER = "barrel"
UPPER = "button_half"


def ring(kit, body, name, a, b, r0, r1, zone, steps=32, mu=0.35):
    q = ellipse(2, n=steps)
    kit.walls(
        body, name, [xyz(a, q * r0), xyz(b, q * r0), xyz(a, q * r1), xyz(b, q * r1)], zone, mu
    )


def _thread(kit, male):
    body = LOWER if male else UPPER
    anchor = JOINT if male else 0.0
    label = "external" if male else "internal"
    zone = "coupling"
    n = 128
    # Helix with short lead-in, rounded trapezoidal flanks, and a flat crest.
    flank = np.array(
        [
            [-0.261, 0],
            [-0.246, 0.080],
            [-0.128, 0.309],
            [-0.101, 0.345],
            [-0.077, 0.355],
            [0.077, 0.355],
            [0.101, 0.345],
            [0.128, 0.309],
            [0.246, 0.080],
            [0.261, 0],
        ]
    )
    if not male:
        flank = flank[::-1]
    t = np.linspace(0.0, 2 * np.pi * 4, 4 * n + 1)

    def section(angle):
        q = angle / (2 * np.pi)
        ht = np.clip(min(q, 4.0 - q) * 3.0, 0.10, 1.0)
        s = flank[:, 0] + (q + (0.0 if male else 0.5)) * PITCH + anchor + 0.39
        r = (3.744 + flank[:, 1] * ht) if male else (4.218 - flank[:, 1] * ht)
        return np.stack([s, r * np.cos(angle), r * np.sin(angle)], axis=1)

    strips = np.array([section(a) for a in t])
    v, f = loft(strips)
    # Winding follows the direction of the tangent, independently of handedness.
    if np.sum(v[f[:, 0]] * np.cross(v[f[:, 1]], v[f[:, 2]])) < 0:
        f = f[:, ::-1]
    kit.part(body, label + " helix", "pale_nylon" if not male else "nickel", (v, f), zone=zone)
    for i in range(0, 4 * n, 4):
        kit.convex(body, f"{label}/helix/{i // 4}", strips[[i, i + 4]].reshape(-1, 3), zone, 0.23)


def _refill(kit, body):
    # Sixfold end crown is an approximation. G2 constrains diameters and total
    # length, not the complete supplier-specific ratchet or its surface finish.
    zone = "point"
    kit.part(
        body,
        "ball",
        "tungsten",
        turn(
            [
                (0.29 - 0.29 * np.cos(a), 0.29 * np.sin(a))
                for a in np.linspace(0.004, np.pi - 0.004, 37)
            ],
            80,
        ),
        zone=zone,
    )
    profile = [
        (0.115, 0.281),
        (0.17, 0.315),
        (0.47, 0.431),
        (0.70, 0.535),
        (0.85, 0.606),
        (0.89, 0.618),
        (1.08, 0.638),
        (1.16, 0.66),
        (1.64, 0.754),
        (2.05, 0.916),
        (2.78, 1.19),
        (2.95, 1.25),
        (3.05, POINT),
        (3.45, POINT),
        (4.05, POINT),
        (4.65, POINT),
        (5.25, POINT),
        (5.95, POINT),
        (6.16, 1.263),
        (6.2, 1.244),
        (6.2, 1.042),
        (5.74, 1.042),
        (3.51, 0.954),
        (2.69, 0.791),
        (1.47, 0.48),
        (0.24, 0.227),
        (0.13, 0.24),
    ]
    kit.part(body, "ball seat and nose", "tip_steel", turn(profile, 128, True), zone=zone)
    kit.part(
        body,
        "feed tube",
        "refill_steel",
        turn(
            [
                (5.77, 1.033),
                (6.20, 1.033),
                (6.20, ROD),
                (16.44, ROD),
                (16.58, 1.154),
                (16.78, 1.154),
                (16.91, ROD),
                (23.20, ROD),
                (23.27, 1.07),
                (23.27, 0.88),
                (5.77, 0.88),
            ],
            96,
            True,
        ),
        zone="stem",
    )
    kit.part(
        body,
        "rolled shoulder",
        "refill_steel",
        turn(
            [
                (23.2, 1.65),
                (23.26, 1.75),
                (23.44, 1.83),
                (24.3, 1.89),
                (26.4, 2.19),
                (29.7, 2.75),
                (30.32, 2.86),
                (30.72, 2.90),
                (31.08, 2.90),
                (31.08, 2.65),
                (30.54, 2.65),
                (23.2, 1.201),
            ],
            112,
            True,
        ),
        zone="shoulder",
    )
    kit.part(
        body,
        "ink reservoir",
        "refill_steel",
        turn(
            [
                (31.08, 2.90),
                (84.8, 2.90),
                (85.25, 2.87),
                (85.57, 2.90),
                (86.2, 2.90),
                (86.25, 2.86),
                (86.25, 2.67),
                (31.08, 2.67),
            ],
            112,
            True,
        ),
        zone="tube",
    )
    bands = []
    for x, h, r in (
        (31.62, 0.25, 2.91),
        (32.5, 0.09, 2.911),
        (82.8, 0.56, 2.91),
        (83.8, 0.09, 2.91),
    ):
        bands.append(turn([(x, r), (x + h, r), (x + h, 2.897), (x, 2.897)], 96, True))
    kit.part(body, "printed circumferential marks", "blue_ink", joined(bands), zone="tube")
    a = np.linspace(0, 2 * np.pi, 300, endpoint=False)
    triangle = (a * 6.0 / (2 * np.pi)) % 1.0
    z = TAIL - 0.6 * (1.0 - np.minimum(triangle / 0.84, (1.0 - triangle) / 0.16))
    grooved = np.clip((np.cos(6 * a) - 0.79) * 5.0, 0.0, 1.0) * 0.235
    unit = np.column_stack((np.cos(a), np.sin(a)))

    def row(x, r):
        return xyz(x, unit * np.broadcast_to(r, len(a))[:, None])

    crown = [
        row(86.25, 2.88),
        row(86.42, 3.0),
        row(86.9, 3.0),
        row(87.17, 3.0 - grooved),
        row(96.80, 3.0 - grooved),
        row(z - 0.04, 3.0 - grooved),
        row(z, 2.94 - grooved),
        row(z, 2.26),
        row(z - 0.1, 2.18),
        row(93.4, 2.18),
        row(86.25, 2.18),
    ]
    kit.part(body, "six lobe crown", "carbon", loft(crown, True), zone="tail")
    kit.part(body, "crown centre", "carbon", turn([(86.23, 2.19), (93.4, 2.19)], 96), zone="tail")
    for i, (x0, r0, x1, r1) in enumerate(
        [
            (0.04, 0.238, 0.86, 0.60),
            (0.86, 0.60, 2.94, 1.25),
            (2.94, 1.25, 3.05, 1.27),
            (23.2, 1.73, 30.74, 2.90),
        ]
    ):
        circle = ellipse(2, n=24)
        kit.convex(
            body,
            "nose" + str(i),
            np.vstack([xyz(x0, r0 * circle), xyz(x1, r1 * circle)]),
            zone if i < 3 else "shoulder",
        )
    for i, (x0, x1, r, z) in enumerate(
        [
            (3.05, 6.2, POINT, zone),
            (6.2, 23.2, ROD, "stem"),
            (30.74, 86.25, 2.90, "tube"),
            (86.25, TAIL, 3.0, "tail"),
        ]
    ):
        kit.cylinder(body, "shank" + str(i), [(x0 + x1) / 2, 0, 0], r, x1 - x0, I, z, 0.49)


def _spring(kit):
    # Last half-turns close against the seat and the refill shoulder.
    angles = np.linspace(0, 2 * np.pi * 12, 12 * 48 + 1)
    q = angles / (2 * np.pi)
    x = 0.14 + np.interp(q, [0, 0.7, 11.3, 12], [0, 0.208, 17.305, 17.54])
    wire = np.stack([x, 1.855 * np.cos(angles), 1.855 * np.sin(angles)], axis=1)
    kit.part(
        "spring", "compression spring", "spring_steel", logtube(wire, 0.133, 12), zone="spring"
    )
    ring(kit, "spring", "seat", 17.4, 17.81, 1.69, 1.989, "spring", 20, 0.25)


def _lower(kit):
    # Conical nib opening and annular spring seat. Outer steel continues to
    # the fine pitch male coupling on the tail of the lower grip.
    kit.part(
        LOWER,
        "nose bushing",
        "polished",
        turn(
            [
                (0.0, 1.54),
                (0.06, 1.617),
                (0.18, 1.67),
                (0.51, 1.766),
                (1.1, 1.889),
                (2.08, 2.055),
                (3.5, 2.257),
                (5.83, 2.53),
                (7.0, 2.655),
                (7.0, 2.23),
                (5.29, 2.23),
                (5.2, 2.15),
                (5.2, 1.56),
                (5.09, 1.41),
                (4.96, EXIT),
                (4.20, EXIT),
                (3.1, EXIT),
                (2.2, EXIT),
                (0.89, EXIT),
                (0.19, EXIT),
                (0.05, 1.413),
                (0.0, 1.468),
            ],
            128,
            True,
        ),
        zone="exit",
    )
    kit.part(
        LOWER,
        "satin grip",
        "brushed",
        turn(
            [
                (7.0, 2.655),
                (7.15, 2.672),
                (15.0, 3.375),
                (23.0, 3.92),
                (31.0, 4.31),
                (44.0, 4.71),
                (58.0, 4.876),
                (67.0, 4.88),
                (71.8, 4.873),
                (71.96, 4.824),
                (72.0, 4.785),
                (72.0, 3.68),
                (67.0, 3.43),
                (56.0, 3.39),
                (31.0, 3.31),
                (26.0, 2.88),
                (21.0, 2.51),
                (17.0, 2.36),
                (7.0, 2.23),
            ],
            128,
            True,
        ),
        zone="grip",
    )
    kit.part(
        LOWER,
        "thread pilot and bore",
        "nickel",
        turn(
            [
                (71.58, 3.746),
                (75.87, 3.746),
                (76.43, 3.70),
                (76.61, 3.56),
                (76.61, 3.48),
                (76.48, 3.34),
                (76.35, 3.275),
                (74.2, 3.275),
                (72, 3.275),
                (71.58, 3.28),
            ],
            112,
            True,
        ),
        zone="coupling",
    )
    _thread(kit, True)
    c = ellipse(2.0, n=32)
    for i, (a, b, r1, r2, s1, s2, name) in enumerate(
        [
            (0.02, 0.23, 1.445, EXIT, 1.57, 1.7, "exit"),
            (0.23, 5.18, EXIT, EXIT, 1.7, 2.46, "exit"),
            (5.18, 7.0, 2.17, 2.23, 2.46, 2.65, "spring"),
            (7, 21, 2.23, 2.51, 2.65, 3.78, "grip"),
            (21, 31, 2.51, 3.31, 3.78, 4.31, "grip"),
            (31, 55, 3.31, 3.39, 4.31, 4.86, "grip"),
            (55, 72, 3.39, 3.40, 4.86, 4.85, "grip"),
            (72, 76.42, 3.275, 3.275, 3.742, 3.742, "coupling"),
            (76.42, 76.6, 3.275, 3.48, 3.742, 3.56, "coupling"),
        ]
    ):
        kit.walls(
            LOWER,
            "tube" + str(i),
            [xyz(a, c * r1), xyz(b, c * r2), xyz(a, c * s1), xyz(b, c * s2)],
            name,
            0.33 if i < 3 else 0.53,
        )


def _upper(kit):
    kit.part(
        UPPER,
        "receiving collar",
        "pale_nylon",
        turn(
            [
                (0.0, 4.397),
                (0.15, 4.48),
                (6.1, 4.48),
                (6.1, 3.30),
                (5.04, 3.30),
                (4.77, 3.54),
                (4.73, 4.217),
                (0.11, 4.217),
                (0, 4.31),
            ],
            128,
            True,
        ),
        zone="coupling",
    )
    _thread(kit, False)
    kit.part(
        UPPER,
        "button shell",
        "brushed",
        turn(
            [
                (0, 4.89),
                (0.12, 4.963),
                (1.5, 4.986),
                (6, 5.0),
                (9.7, 4.99),
                (16, 4.94),
                (26.0, 4.785),
                (36.0, 4.582),
                (43.0, 4.38),
                (47.9, 4.17),
                (48.6, 3.99),
                (48.8, 3.82),
                (48.8, 3.52),
                (41.0, 3.52),
                (37.1, 3.77),
                (20.0, 4.07),
                (7.0, 4.48),
                (0.0, 4.491),
            ],
            128,
            True,
        ),
        zone="cap",
    )
    kit.part(
        UPPER,
        "pusher rim",
        "polished",
        turn(
            [
                (48.7, 4.0),
                (48.82, 4.078),
                (49.19, 4.047),
                (49.33, 3.93),
                (49.33, 3.39),
                (48.7, 3.39),
            ],
            96,
            True,
        ),
        zone="button",
    )
    kit.part(
        UPPER,
        "push button",
        "polished",
        turn(
            [
                (47.2, 3.264),
                (53.57, 3.257),
                (55.20, 3.18),
                (55.62, 3.04),
                (55.725, 2.91),
                (55.725, 2.7),
                (55.78, 2.24),
                (55.97, 1.0),
                (56.0, 0.37),
            ],
            112,
        ),
        zone="button",
    )
    kit.part(
        UPPER,
        "internal cam stop",
        "carbon",
        turn([(24.45, 3.5), (30.2, 3.5), (31.0, 3.1)], 80),
        zone="detent",
    )
    for i, (a, b, r1, r2) in enumerate([(0, 4.78, 4.218, 4.975), (4.78, 24.45, 3.35, 4.81)]):
        ring(kit, UPPER, "cap" + str(i), a, b, r1, r2, "coupling" if not i else "cap", 32, 0.39)
    kit.cylinder(UPPER, "plunger", [36.62, 0, 0], 4.29, 24.34, I, "cap")
    kit.cylinder(UPPER, "crown", [52.3, 0, 0], 3.25, 7.4, I, "button")
    shape = [
        (7.9, 0),
        (12.05, -1.96),
        (11.49, -0.66),
        (35.2, -0.66),
        (37.14, -1.79),
        (46.3, -1.68),
        (47.56, -1.02),
        (47.8, 0),
        (47.56, 1.02),
        (46.3, 1.68),
        (37.14, 1.79),
        (35.2, 0.66),
        (11.49, 0.66),
        (12.05, 1.96),
    ]
    v, f = extrusion(shape, 0.46)
    v[:, 2] += np.interp(
        v[:, 0], [7, 11.49, 12.05, 35.2, 46.3, 47.8], [5.45, 5.98, 6.05, 5.91, 5.38, 4.20]
    )
    kit.part(UPPER, "arrow clip", "polished", (v, f), zone="clip")
    kit.part(
        UPPER,
        "clip return",
        "polished",
        turn([(-0.56, 0.45), (0.0, 0.72), (0.57, 0.5)], 56),
        [10.43, 0, 5.416],
        rot("y", 90),
        "clip",
    )
    details = []
    for j in range(7):
        for sign in [-1, 1]:
            x = 37.9 + 1.11 * j
            z = lambda q: 6.17 - (q - 35.2) * 0.048
            details.append(
                logtube([[x, 0.17 * sign, z(x)], [x - 0.69, 1.52 * sign, z(x - 0.69)]], 0.066, 10)
            )
    kit.part(UPPER, "clip feather lines", "nickel", joined(details), zone="clip")
    kit.box(UPPER, "clip", [28.2, 0, 5.82], [38.8, 1.61, 0.57], zone="clip")
    kit.box(UPPER, "clip top", [42.0, 0, 5.27], [10, 3.43, 1.04], zone="clip")


def make(exchange=True):
    kit = Kit("jotter")
    kit.dims.update(
        length=128.0,
        max_diameter=10.0,
        pitch=PITCH,
        nominal_ISO_G2=TAIL,
        tip_diameter=2 * POINT,
        guide_diameter=2 * EXIT,
        tank_diameter=5.8,
        crown_diameter=6.0,
        front_shoulder=SHOULDER,
        joint_plane=JOINT,
    )
    _lower(kit)
    _upper(kit)
    _spring(kit)
    _refill(kit, "cartridge")
    if exchange:
        _refill(kit, "spent")
    return kit
