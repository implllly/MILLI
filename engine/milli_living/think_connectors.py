"""ThinkPad P52 and X230. Cabinet dimensions and connector sections are separate.

Port origins come from the rear projections in the product guides. Contact
spring and pin envelopes are independent fit assumptions, not electrical CAD.
"""

import numpy as np

from .modelkit import (
    UP,
    I,
    bezel,
    ellipse,
    extrusion,
    joined,
    loft,
    orient,
    rot,
    rounded,
    slab,
    turn,
    xyz,
)
from .power_design import walls


def _ring(k, body, name, x0, x1, r1, r2, n=28, zone="inlet"):
    k.walls(
        body,
        name,
        [xyz(x, ellipse(2 * r, n=n)) for x, r in [(x0, r1), (x1, r1), (x1, r2), (x0, r2)]],
        zone,
    )


def _slim(k):
    def add(label, mat, data, p=(0, 0, 0), R=I):
        k.part("computer", label, mat, data, p, R, "inlet")

    outline = [
        (0.05, 14.21, 7.714, 1.526),
        (0.174, 14.45, 7.954, 1.646),
        (11.93, 14.45, 7.954, 1.646),
    ]
    inline = [
        (11.93, 11.315, 4.84, 0.748),
        (0.476, 11.315, 4.84, 0.748),
        (0.119, 11.73, 5.255, 0.956),
        (0.05, 11.976, 5.50, 1.079),
    ]
    add("Slim Tip socket", "yellow_pbt", bezel(outline + inline, 20))
    add(
        "keeper",
        "tp_well",
        bezel(
            [
                (0.0, 14.85, 8.31, 1.82),
                (0.96, 14.85, 8.31, 1.82),
                (0.96, 14.46, 7.97, 1.651),
                (0.083, 14.46, 7.97, 1.651),
                (0, 14.665, 8.173, 1.752),
            ],
            16,
        ),
    )
    add(
        "recess floor",
        "tp_well",
        bezel([(11.721, 13.52, 6.84, 1.28), (12.541, 13.52, 6.84, 1.28)], 12, False),
    )
    add(
        "sense return",
        "yellow_pbt",
        turn(
            [
                (1.964, 0.898),
                (2.146, 1.082),
                (11.87, 1.082),
                (11.87, 0.692),
                (2.166, 0.692),
                (1.964, 0.809),
            ],
            72,
            True,
        ),
    )
    add(
        "sense sleeve",
        "usb_gold",
        turn(
            [(2.204, 0.693), (11.951, 0.693), (11.951, 0.526), (2.392, 0.526), (2.204, 0.65)],
            72,
            True,
        ),
    )
    for s in [-1, 1]:
        # Small sprung lands are modelled in their free position.
        r = bezel(
            [
                (1.373, 0.663, 1.663, 0.238),
                (1.611, 1.092, 2.235, 0.318),
                (2.095, 1.223, 2.462, 0.427),
                (11.918, 1.223, 2.462, 0.427),
            ],
            12,
            False,
        )
        add(f"fork {s}", "usb_steel", r, (0, s * 2.998, 0))
        k.box("computer", f"land {s}", [6.744, s * 2.998, 0], [10.32, 1.223, 2.462], zone="inlet")
        for i in [-1, 1]:
            add(
                f"side spring {s} {i}",
                "usb_steel",
                slab((5.311, 1.306, 0.18), 0.257, 0.04, 6),
                (4.503, s * 3.78, i * 2.407),
            )
            k.box(
                "computer",
                f"spring {s} {i}",
                (4.503, s * 3.78, i * 2.407),
                (5.311, 1.306, 0.18),
                zone="inlet",
            )
    walls(
        k,
        "computer",
        "rectangular-entry",
        [(0.05, *outline[0][1:]), (0.476, *outline[1][1:])],
        inline[1::2],
        "inlet",
        n=8,
    )
    walls(
        k,
        "computer",
        "rectangular-channel",
        [(0.476, *outline[1][1:]), outline[2]],
        inline[:2],
        "inlet",
        n=8,
    )
    _ring(k, "computer", "sense", 2.014, 11.86, 1.082, 0.526, 20)
    k.box("computer", "blind stop", [12.125, 0, 0], [0.808, 13.52, 6.84], zone="inlet")
    return rounded(14.85, 8.31, 1.82, 20)


def _round(k):
    def add(label, mat, data, p=(0, 0, 0), R=I):
        k.part("computer", label, mat, data, p, R, "inlet")

    add(
        "DC jack shield",
        "tp_well",
        turn(
            [
                (0.0, 5.935),
                (0.129, 6.136),
                (11.89, 6.136),
                (11.89, 5.619),
                (0.143, 5.619),
                (0.0, 5.742),
            ],
            108,
            True,
        ),
    )
    add(
        "yellow bushing",
        "yellow_pbt",
        turn(
            [
                (0.048, 5.424),
                (0.142, 5.641),
                (11.711, 5.641),
                (11.711, 4.172),
                (0.522, 4.172),
                (0.224, 4.342),
                (0.048, 4.584),
            ],
            120,
            True,
        ),
    )
    add(
        "ground barrel",
        "usb_steel",
        turn(
            [(0.64, 4.185), (11.603, 4.185), (11.603, 4.107), (1.09, 4.107), (0.64, 4.164)],
            100,
            True,
        ),
    )
    add(
        "socket post",
        "yellow_pbt",
        turn(
            [
                (1.156, 2.273),
                (1.249, 2.427),
                (1.481, 2.514),
                (11.616, 2.514),
                (11.616, 0.856),
                (1.433, 0.856),
                (1.156, 1.104),
            ],
            100,
            True,
        ),
    )
    add(
        "pin receiver",
        "usb_steel",
        turn(
            [(1.476, 0.868), (11.738, 0.868), (11.738, 0.594), (1.667, 0.594), (1.476, 0.793)],
            84,
            True,
        ),
    )
    add(
        "inner barrel",
        "usb_steel",
        turn(
            [(1.974, 2.535), (2.291, 2.622), (11.611, 2.622), (11.611, 2.507), (1.974, 2.507)],
            108,
            True,
        ),
    )
    add("backstop", "tp_well", turn([(11.352, 5.39), (12.177, 5.39)], 80))
    for j in range(3):
        a = rot("x", 120 * j + 6)
        add(
            f"spring {j}",
            "usb_steel",
            slab((5.041, 1.29, 0.149), 0.216, 0.044),
            (a @ [4.492, 0, 4.107]),
            a,
        )
        k.box(
            "computer",
            f"spring {j}",
            a @ [4.492, 0, 4.107],
            (5.041, 1.29, 0.149),
            a,
            "inlet",
        )
    _ring(k, "computer", "dc-sleeve", 0.056, 11.697, 6.137, 4.094, 48)
    _ring(k, "computer", "dc-core", 1.173, 11.617, 2.617, 0.594, 32)
    k.cylinder("computer", "backstop", [11.778, 0, 0], 5.39, 0.85, zone="inlet")
    return ellipse(12.276, n=112)


def _pin(k, r, depth):
    data = turn(
        [(-depth, r), (-2.167, r), (-1.929, r * 0.87), (-1.823, r * 0.62), (-1.806, r * 0.49)], 72
    )
    k.part("plug", "ID contact", "usb_gold", data, zone="tip")
    k.cylinder("plug", "ID pin", [-(depth + 1.806) / 2, 0, 0], r, depth - 1.806, zone="tip")


def plug(k):
    slim = k.product == "p52"

    def tip(label, mat, data, p=(0, 0, 0), R=I):
        k.part("plug", label, mat, data, p, R, "tip")

    def handle(label, mat, data, p=(0, 0, 0), R=I):
        k.part("plug", label, mat, data, p, R, "grip")

    if slim:
        # A bright insulating lip leads the steel sleeve. The sense pin is
        # recessed inside, surrounded by space for the mating return and fork.
        shell = [
            (-11.652, 11.0, 4.5, 0.703),
            (-0.802, 11.0, 4.5, 0.703),
            (-0.744, 10.954, 4.454, 0.68),
            (-0.744, 10.451, 3.951, 0.431),
            (-11.652, 10.451, 3.951, 0.431),
        ]
        tip("outer contact", "usb_steel", bezel(shell, 18))
        outer = [
            (-11.651, 10.461, 3.961, 0.438),
            (-0.747, 10.461, 3.961, 0.438),
            (-0.745, 10.94, 4.44, 0.683),
            (-0.281, 10.94, 4.44, 0.683),
            (-0.091, 10.729, 4.229, 0.577),
            (0.0, 10.442, 3.942, 0.434),
        ]
        inner = [
            (0.0, 9.621, 3.351, 0.39),
            (-0.248, 9.277, 3.007, 0.255),
            (-11.62, 9.277, 3.007, 0.255),
        ]
        tip("yellow lip", "yellow_pbt", bezel(outer + inner, 20))
        tip(
            "return",
            "usb_steel",
            bezel(
                [
                    (-11.635, 9.287, 3.017, 0.26),
                    (-0.729, 9.287, 3.017, 0.26),
                    (-0.729, 9.156, 2.886, 0.194),
                    (-11.635, 9.156, 2.886, 0.194),
                ],
                16,
            ),
        )
        tip(
            "heel",
            "tp_well",
            bezel([(-11.94, 9.633, 3.863, 0.31), (-10.66, 9.633, 3.863, 0.31)], 12, False),
        )
        for s in [-1, 1]:
            tip(
                f"crimp {s}",
                "tungsten",
                slab((1.522, 2.026, 0.02), 0.221, 0.008),
                (-6.71, 0, 2.248 * s),
            )
        walls(
            k,
            "plug",
            "slim-wall",
            shell[:2],
            [(-11.652, 9.156, 2.886, 0.194), (-0.802, 9.156, 2.886, 0.194)],
            "tip",
            n=9,
        )
        walls(
            k,
            "plug",
            "slim-entry",
            [shell[1], outer[3], outer[-1]],
            [inner[0], inner[1], (-0.802, *inner[1][1:])],
            "tip",
            n=9,
        )
        k.box("plug", "heel", [-11.3, 0, 0], (1.28, 9.633, 3.863), zone="tip")
        _pin(k, 0.429, 10.671)
        handle(
            "flare",
            "tp_well",
            bezel(
                [
                    (-14.61, 17.181, 9.713, 2.38),
                    (-11.57, 17.181, 9.713, 2.38),
                    (-11.5, 16.241, 8.773, 1.91),
                ],
                16,
                False,
            ),
        )
        body = [
            (-35.77, 13.417, 8.561, 2.674),
            (-35.12, 14.946, 10.09, 3.439),
            (-33.821, 15.446, 10.59, 3.689),
            (-15.021, 17.964, 10.59, 2.814),
            (-12.206, 17.964, 10.59, 2.814),
            (-11.814, 17.196, 9.822, 2.43),
        ]
        handle("slim grip", "black_tpe", bezel(body, 14, False))
        for side in [-1, 1]:
            for j in range(4):
                handle(
                    f"ridges {side} {j}",
                    "black_tpe",
                    slab((0.673, 8.171, 0.202), 0.294, 0.092, 6),
                    (-19.333 - 2.524 * j, 0, 5.311 * side),
                )
        k.convex(
            "plug",
            "slim-grip",
            np.vstack([xyz(x, rounded(w, h, r, 8)) for x, w, h, r in body]),
            "grip",
            0.577,
        )
        k.box("plug", "flare", (-12.16, 0, 0), (1.32, 16.12, 8.77), zone="grip", mu=0.577)
        k.dims.update(
            cavity=[11.315, 4.84],
            plug=[11.0, 4.5],
            inner=[9.156, 2.886],
            projection=11.5,
            usable_depth=11.19,
            sense_diameter=0.858,
            rest_height=5.412,
            cable_exit=-48.247,
            cord_radius=2.305,
        )
        x0 = -35.57
    else:
        tip(
            "round outer contact",
            "usb_steel",
            turn(
                [(-11.314, 3.95), (-0.835, 3.95), (-0.78, 3.883), (-0.78, 3.522), (-11.314, 3.522)],
                120,
                True,
            ),
        )
        tip(
            "round isolator",
            "yellow_pbt",
            turn(
                [
                    (-11.314, 3.539),
                    (-0.778, 3.539),
                    (-0.778, 3.898),
                    (-0.434, 3.898),
                    (-0.19, 3.84),
                    (-0.044, 3.689),
                    (0.0, 3.563),
                    (0.0, 3.023),
                    (-0.109, 2.869),
                    (-0.248, 2.818),
                    (-11.314, 2.818),
                ],
                120,
                True,
            ),
        )
        tip(
            "inner contact",
            "usb_steel",
            turn([(-11.314, 2.829), (-0.642, 2.829), (-0.802, 2.75), (-11.314, 2.75)], 100, True),
        )
        tip("heel", "tp_well", turn([(-11.649, 3.521), (-10.258, 3.521)], 72))
        _ring(k, "plug", "dc-wall", -11.22, -0.394, 3.95, 2.75, 48, "tip")
        _ring(k, "plug", "dc-head", -0.394, -0.03, 3.837, 2.878, 48, "tip")
        _pin(k, 0.479, 10.313)
        k.cylinder("plug", "heel", [-10.93, 0, 0], 3.5, 1.344, zone="tip")
        handle(
            "round grip",
            "black_tpe",
            turn(
                [
                    (-34.156, 4.578),
                    (-33.922, 5.445),
                    (-33.275, 5.994),
                    (-32.783, 6.054),
                    (-22.9, 6.31),
                    (-14.46, 6.635),
                    (-12.025, 6.635),
                    (-11.772, 6.535),
                    (-11.528, 6.279),
                    (-11.426, 5.65),
                    (-11.0, 5.496),
                ],
                84,
            ),
        )
        handle(
            "grip ring",
            "tp_well",
            turn([(-11.628, 5.93), (-11.408, 5.711), (-11.408, 5.532), (-11.628, 5.532)], 64, True),
        )
        for j in range(3):
            x = -18.54 - j * 3.24
            r = 6.643 - 0.108 * j
            handle(
                f"rib {j}",
                "black_tpe",
                turn(
                    [
                        (x - 0.664, r - 0.299),
                        (x - 0.55, r - 0.155),
                        (x - 0.216, r),
                        (x + 0.218, r),
                        (x + 0.537, r - 0.129),
                        (x + 0.672, r - 0.282),
                        (x + 0.672, r - 0.61),
                        (x - 0.664, r - 0.61),
                    ],
                    72,
                    True,
                ),
            )
        k.cylinder("plug", "round-grip", [-22.598, 0, 0], 6.63, 22.991, zone="grip", mu=0.612)
        k.dims.update(
            cavity=[8.214, 8.214],
            plug=[7.9, 7.9],
            inner=[5.5, 5.5],
            projection=11.0,
            usable_depth=10.71,
            sense_diameter=0.958,
            rest_height=6.646,
            cable_exit=-46.626,
            cord_radius=2.01,
        )
        x0 = -33.948
    radius = k.dims["cord_radius"]
    prof = [(-12.713, radius + 0.233), (-12.592, radius + 0.541)]
    for j in range(5):
        x = -11.317 + j * 2.16
        r = radius + 0.632 + 0.163 * j
        prof.extend(
            [(x - 0.569, r), (x - 0.481, r - 0.387), (x + 0.257, r - 0.347), (x + 0.399, r + 0.097)]
        )
    prof.extend([(-0.994, radius + 1.71), (0.109, radius + 1.99)])
    handle("strain relief", "black_tpe", turn(prof, 76), (x0, 0, 0))
    k.cylinder("plug", "flex-tail", (x0 - 6.354, 0, 0), radius + 0.863, 12.71, zone="grip", mu=0.58)


def _rear(b):
    """Cut through the rear skin; the core is recessed behind every socket."""
    from .notebooks import label

    k, w, d, z, f, port = b.k, b.w, b.d, b.z, b.feet, b.port
    wide = b.wide
    floor = 4.36 if wide else 3.34
    top = z - 1.493
    t = 15.2
    # Square rear, lowered forward edge. The two shell halves meet on a thin lip.
    points = rounded(w, d, 5.131 if wide else 3.341, 14)
    front = np.clip((-points[:, 1] + 18.0) / (d / 2 + 17.0), 0, 1)
    lower = points * np.array([0.981, 0.957])
    rows = [
        xyz(f + front * (3.19 if wide else 2.23), lower),
        xyz(f + 0.693 + front * (3.274 if wide else 2.307), points * [0.993, 0.982]),
        xyz(floor + front * (2.996 if wide else 2.178), points),
    ]
    # Axial coordinate is local Z. Compress the boundary where side panels begin.
    floor_case = orient(
        loft(rows + [xyz(floor + 0.01 + front * (3.19 if wide else 2.32), points)]), R=UP
    )
    b.part("lower pan", "tp_well", floor_case)
    outline = rounded(w, d - t, 4.81 if wide else 3.35, 10) + [0, -t / 2]
    b.part("midframe", "tp_lid", extrusion(outline, top - floor), (0, 0, (top + floor) / 2))
    b.small(
        "rear core",
        "tp_well",
        (0, d / 2 - 14.217, (top + floor) / 2),
        (w - 8.34, 3.01, top - floor),
        0.327,
        0.162,
    )
    for side in [-1, 1]:
        b.small(
            f"corner {side}",
            "tp_lid",
            (side * (w / 2 - 4.538), d / 2 - 9.49, (floor + top) / 2),
            (9.076, 18.976, top - floor),
            2.471,
            0.342,
        )
    panel_height = top - floor
    middle = (top + floor) * 0.5
    opening = _slim(k) if wide else _round(k)
    holelist = [opening + [0, port - middle]]

    # Cropped panel is authored in socket coordinates, +Y pointing toward
    # the left of an observer standing behind the computer.
    def recess(name, y, zc, width, h, rounding, bg="keyboard_tray", tongue=False):
        holelist.append(rounded(width, h, rounding, 6) + [y, zc - middle])
        k.part(
            "computer",
            name + " lining",
            bg,
            bezel(
                [
                    (2.0, width + 0.19, h + 0.19, rounding + 0.095),
                    (4.4, width + 0.19, h + 0.19, rounding + 0.095),
                ],
                6,
                False,
            ),
            (0, y, zc - port),
            zone="ports",
        )
        if tongue:
            k.part(
                "computer",
                name + " tongue",
                "tp_pan",
                slab((1.37, width * 0.693, h * 0.245), 0.297, 0.086, 4),
                (1.49, y, zc - port),
                zone="ports",
            )

    if wide:
        for s in [-1, 1]:
            for j in range(8):
                y = b.offset + s * (103.32 + j * 8.907)
                recess(f"air slot {s} {j}", y, port - 0.619, 7.41, 8.282, 0.41)
        recess("C2", 17.121, port, 9.03, 3.42, 1.71, tongue=True)
        recess("C1", 45.121, port, 9.03, 3.42, 1.71, tongue=True)
        recess("HDMI", 64.661, port, 14.9, 5.2, 0.873, tongue=True)
        recess("LAN", 86.45, port - 0.897, 16.24, 12.33, 0.606)
        prongs = []
        for j in range(8):
            prongs.append(
                orient(slab((0.573, 0.31, 2.177), 0.095, 0.061), [1.883, 82.88 + j * 1.022, -5.172])
            )
        k.part("computer", "LAN springs", "usb_gold", joined(prongs), zone="ports")
    else:
        for j in range(4):
            for sign in [-1, 1]:
                recess(
                    f"exhaust {j} {sign}",
                    -17.31 - 6.82 * j,
                    port + sign * 2.68,
                    5.371,
                    3.943,
                    0.374,
                )
        # The six-cell pack terminates just inboard of the round input.
        b.small(
            "pack seam",
            "bezel_black",
            (24.61, d / 2 - 0.31, middle - 0.67),
            (210.79, 2.96, panel_height - 0.021),
            1.115,
            0.413,
            z="ports",
        )
        b.small(
            "battery",
            "tp_lid",
            (24.61, d / 2 + 1.128, middle - 0.67),
            (208.81, 4.979, panel_height - 0.62),
            2.17,
            0.916,
            z="ports",
        )
        for x in [-68.0, 116.0]:
            b.small(
                f"battery foot {x}",
                "black_tpe",
                (x, d / 2 - 0.5, 2.51),
                (11.82, 7.01, 3.73),
                1.097,
                0.53,
                z="ports",
            )
    panel = rounded(w - 15.281, panel_height, 0.209, 6) + [b.offset, 0]
    k.part(
        "computer",
        "rear bezel",
        "tp_shell",
        extrusion(panel, 1.711, holelist),
        (0.856, 0, middle - port),
        UP.T,
        "ports",
    )
    b.frame(12.692, (14.85, 8.31) if wide else (12.276, 12.276))
    for s in [-1, 1]:
        for j in [-1, 1]:
            pos = (s * (w / 2 - 19.0), j * (d / 2 - 14.0), f / 2)
            b.small(f"foot {s} {j}", "black_tpe", pos, (27.21, 10.491, f), 2.19, 0.499)
            b.collision(f"foot {s} {j}", pos, (27.21, 10.491, f), mu=0.72)
    # The ports along the two sides are exterior details, not alternate task sockets.
    vents = 9 if wide else 5
    for s in [-1, 1] if wide else [-1]:
        for j in range(vents):
            for h in [-1, 1]:
                b.small(
                    f"side air {s} {j} {h}",
                    "keyboard_tray",
                    (
                        s * w / 2,
                        d / 2 - (33.7 if wide else 22.0) - 8.911 * j,
                        port - 1.077 + 2.777 * h,
                    ),
                    (0.117, 7.33, 4.119),
                    0.043,
                    z="ports",
                )
    sides = (
        [
            (-1, 16.0, 14.63, 6.77),
            (-1, -15.0, 35.574, 3.351),
            (-1, -85.0, 56.71, 1.923),
            (1, -25.0, 4.0, 4.0),
            (1, -6.0, 14.63, 6.77),
            (1, 11.631, 14.63, 6.77),
            (1, 27.21, 8.45, 4.573),
        ]
        if wide
        else [
            (-1, 34.8, 14.63, 6.77),
            (-1, 4.9, 23.31, 10.436),
            (-1, -23.88, 8.61, 4.473),
            (-1, -43.21, 14.63, 6.77),
            (-1, -72.1, 21.33, 2.714),
            (1, -29.0, 4.0, 4.0),
            (1, -51.22, 16.46, 11.74),
            (1, -72.7, 14.63, 6.77),
        ]
    )
    for s, y, width, height in sides:
        b.small(
            f"side port {s} {y}",
            "keyboard_tray",
            (s * w / 2, y, port),
            (0.27, width, height),
            0.11,
            0.044,
            z="ports",
        )
        if height > 4.2:
            b.small(
                f"lozenge {s} {y}",
                "yellow_pbt" if height == 6.77 and (s == -1 if wide else s == 1) else "tp_pan",
                (s * (w / 2 + 0.087), y, port + height * 0.203),
                (0.193, width * 0.82, height * 0.274),
                0.074,
                0.018,
                z="ports",
            )
    if wide:
        for x in [-62.0, -33.0]:
            b.part(f"thunderbolt {x}", "laser", label("ϟ", [x, d / 2 - 4.24, z + 0.008], 2.71))
    # Raised mark on the desk side of the connector, independent of material.
    k.part(
        "computer",
        "inlet stripe",
        "laser",
        slab((0.19, 3.273, 0.293), 0.061, 0.021),
        (-0.02, -10.128, 1.693),
        zone="ports",
    )


def _deck(b):
    from .notebooks import _grille, label

    wide = b.wide
    w, d, z = b.w, b.d, b.z
    kw = 359.77 if wide else 291.0
    y0 = 36.998 if wide else 17.251
    H = 112.63
    X = -47.977 if wide else -18.46
    Y = -72.85 if wide else -70.69
    pw, ph = (101.311, 97.28) if wide else (77.081, 60.761)
    # A recessed tray and an inset trackpad, with separate physical buttons.
    pocket = rounded(kw, H, 2.717, 11) + [0, y0]
    touch = rounded(pw, ph, 1.916, 11) + [X, Y]
    plate = extrusion(rounded(w, d, 4.911 if wide else 3.44, 12), 1.492, [pocket, touch])
    b.part("palmrest", "tp_shell", plate, (0, 0, z - 0.746))
    b.small(
        "keyboard recess", "tp_well", (0, y0, z - 0.884), (kw, H, 1.203), 2.714, 0.248, z="keyboard"
    )
    b.small(
        "touch recess",
        "keyboard_tray",
        (X, Y, z - 0.873),
        (pw, ph, 1.294),
        1.912,
        0.27,
        z="keyboard",
    )
    center = Y if wide else Y - 6.84
    b.small(
        "precision pad",
        "tp_pad",
        (X, center, z - 0.237),
        (pw - 2.41, ph - (29.8 if wide else 15.821), 1.01),
        1.31,
        0.191,
        z="keyboard",
    )
    if not wide:
        nodes = []
        for x in np.arange(-33.105, 33.2, 1.906):
            for y in np.arange(-17.15, 17.32, 1.905):
                nodes.append(
                    orient(
                        turn([(-0.05, 0.339), (0.072, 0.237)], 7),
                        [X + x, center + y, z + 0.292],
                        UP,
                    )
                )
        b.part("touch dimple grid", "tp_pan", joined(nodes), z="keyboard")
    for sign in [-1, 1] if wide else [1]:
        h = 13.484 if sign == 1 else 11.646
        y = Y + sign * (ph / 2 - 0.751 - h / 2)
        start = X - pw / 2 + 0.861
        for n, frac in enumerate([0.407, 0.186, 0.407]):
            size = (pw - 1.722) * frac
            x = start + size * 0.5
            b.small(
                f"pointing key {n} {sign}",
                "tp_lid",
                (x, y, z + 0.349),
                (size - 0.591, h, 1.397),
                1.18,
                0.586,
                z="keyboard",
            )
            if sign == 1 and n != 1:
                b.small(
                    f"marker {n}",
                    "tp_red",
                    (x, y - h / 2 + 1.317, z + 1.052),
                    (size - 2.631, 1.041, 0.067),
                    0.376,
                    0.03,
                    z="keyboard",
                )
            if n == 1 and sign == 1:
                for j in range(4):
                    b.small(
                        f"grip {j}",
                        "tp_pan",
                        (x, y + 2.1 - j * 1.377, z + 1.096),
                        (size - 4.8, 0.811, 0.291),
                        0.388,
                        0.137,
                        z="keyboard",
                    )
            start += size
    if wide:
        b.small(
            "fingerprint reader",
            "tp_lid",
            (74.0, -48.2, z + 0.071),
            (12.1, 14.11, 0.37),
            1.61,
            0.126,
        )
        b.small(
            "fingerprint sensor",
            "bezel_black",
            (74.0, -48.2, z + 0.273),
            (10.71, 11.042, 0.207),
            0.919,
            0.084,
        )
        b.small(
            "speaker strip",
            "tp_lid",
            (-1.0, d / 2 - 20.36, z + 0.06),
            (279.56, 8.48, 0.13),
            0.63,
            0.028,
        )
        b.part(
            "grille", "tp_well", _grille(272.0, 7.36, 1.13, 1.11), (-1.0, d / 2 - 20.36, z + 0.132)
        )
    else:
        for i in range(5):
            x = -120.0 + i * 15.73
            b.small(
                f"media {i}",
                "tp_lid" if i < 4 else "tp_blue",
                (x, 83.0, z + 0.267),
                (14.205, 6.771, 0.886),
                1.816,
                0.342,
            )
            b.part(
                f"media symbol {i}",
                "laser",
                label(["-", "+", "m", "o", "Fn"][i], [x, 83.0, z + 0.719], 1.718),
            )
    x, y = w / 2 - 24.63, d / 2 - (22.28 if wide else 20.31)
    for j, (r, mat) in enumerate([(6.837, "tp_well"), (5.666, "tp_pan"), (4.843, "tp_lid")]):
        b.part(
            f"power {j}",
            mat,
            turn([(-0.112, r), (0.141, r - 0.089), (0.21, r - 0.273)], 48),
            (x, y, z + 0.163 * j),
            UP,
        )
    b.part(
        "power indicator",
        "status_off",
        turn([(-0.155, 0.962), (0.093, 0.832)], 28),
        (x, y, z + 0.608),
        UP,
    )
    # Typeset model family mark, not a scan of a manufacturer's artwork.
    mark = [w / 2 - 36.0, -d / 2 + 27.0, z + 0.018]
    b.part("palmrest letters", "laser", label("ThinkPad", mark, 5.653, 32.0))
    b.part(
        "red dot",
        "tp_red",
        turn([(-0.042, 0.777), (0.062, 0.711)], 32),
        np.array(mark) + rot("z", 32) @ [-7.0, 3.53, 0.038],
        UP,
    )


def base(k, constructor):
    if k.product == "p52":
        b = constructor(k, 377.4, 252.3, 22.87, 2.782, 12.557, 77.68)
        k.dims.update(nominal_height=29.4, display_diagonal_in=15.6)
    else:
        b = constructor(k, 305.0, 206.5, 19.66, 2.327, 10.925, 89.76)
        k.dims.update(nominal_height=26.6, display_diagonal_in=12.5)
    _rear(b)
    _deck(b)
    return b
