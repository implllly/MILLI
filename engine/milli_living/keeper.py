"""Visible keepers for two hardware studies. All coordinates in mm.

The 2100-24 catalogue specifies a 7 mm bolt projection. A linear drive
over a quarter turn is an inspection assumption. No pin code or hidden
housing magnet is used. The C-334 cam is mounted with its long arm along
local +Y toward a separate folded catch fixed to the lid.
"""

import numpy as np

from .modelkit import UP, I, ellipse, extrusion, rot, rounded, slab, turn

TRAVEL = 7.0
THROW_RAD = np.pi / 2
DOOR_INNER = 24.33
BOLT_X = DOOR_INNER + 5.0 + 1.75
SIDE_Y = 16.94
BAR = 1.585
CAM_X = 25.78
LID_GAP = 21.65


def piece(k, body, name, center, dims, zone="mechanism", mat="usb_steel", R=I):
    k.part(body, name, mat, slab(dims, 0.12, 0.038), center, R, zone)
    k.box(body, name, center, dims, R, zone)


def strike_side(k, D, height, center, *, bores=()):
    # The pocket is stopped before the outer face of the cabinet.
    a = 25.0
    b = D
    zlo = center - height / 2
    zhi = center + height / 2
    x = BOLT_X
    bottom, top = -13.83, 13.83
    left, right = x - 3.51, x + 3.51
    inner = SIDE_Y
    depth = 7.48

    def strip(tag, u, v, p, q, beg, end):
        k.box(
            "cabinet",
            tag,
            [(u + v) * 0.5, (beg + end) * 0.5, (p + q) * 0.5],
            [v - u, end - beg, q - p],
            zone="furniture",
            mu=0.552,
        )

    # XY plane of the stock goes to XZ. Extrusion faces local -Y.
    outline = rounded(b - a, height, 1.11, 8) + [(a + b) / 2, center]
    hole = rounded(right - left, top - bottom, 0.68, 6) + [x, 0]
    k.part(
        "cabinet",
        "mortised stile",
        "white_oak",
        extrusion(outline, depth, [hole, *bores]),
        [0, inner + depth * 0.5, 0],
        rot("x", 90),
        "furniture",
    )
    strip("stile fore", a, left, zlo, zhi, inner, inner + depth)
    strip("stile aft", right, b, zlo, zhi, inner, inner + depth)
    strip("stile top", left, right, top, zhi, inner, inner + depth)
    strip("stile bottom", left, right, zlo, bottom, inner, inner + depth)
    piece(
        k,
        "cabinet",
        "outer stile",
        [(a + b) / 2, inner + (depth + 14.166) / 2, center],
        [b - a, 14.166 - depth, height],
        "furniture",
        "white_oak",
    )
    # 12 x 55 strike with central 5 x 25 window, fixing holes 43 apart.
    outline = rounded(12, 55, 0.36)
    slot = rounded(5, 25, 0.29, 6)
    cuts = [slot, *[ellipse(3.2, n=40) + [0, s * 21.5] for s in [-1, 1]]]
    k.part(
        "cabinet",
        "2100 counterplate",
        "rim_steel",
        extrusion(outline, 0.8, cuts),
        [x, inner - 0.4, 0],
        rot("x", 90),
        "strike",
    )
    for s in (-1, 1):
        k.box(
            "cabinet",
            "counterplate stile" + str(s),
            [x + s * 4.25, inner - 0.4, 0],
            [3.5, 0.8, 55],
            zone="strike",
        )
        k.box(
            "cabinet",
            "counterplate end" + str(s),
            [x, inner - 0.4, s * 20],
            [5, 0.8, 15],
            zone="strike",
        )
        k.part(
            "cabinet",
            "fixing" + str(s),
            "usb_steel",
            turn([(-0.94, 2.42), (-0.79, 2.55), (-0.52, 1.52), (0.67, 1.52)], 40),
            [x, inner, s * 21.5],
            rot("z", 90),
            "strike",
        )


def deadbolt(k, depth):
    body = "lock"
    # Rear housing and two cover stampings. The bolt passes through an
    # aperture in the edge. Four screw positions use the 26 x 35 pattern.
    x0 = DOOR_INNER
    u = -3.0
    k.part(
        body,
        "receiving neck",
        "nickel",
        turn([(depth - 0.07, 9.0), (x0, 9.0), (x0, 3.71), (depth - 0.07, 3.71)], 72, True),
        zone="mechanism",
    )
    openings = [ellipse(3.5, n=48) + [i * 13, j * 17.5] for i in [-1, 1] for j in [-1, 1]]
    for label, x, w in [("bottom", x0 + 1.90, 3.80), ("cover", x0 + 9.46, 1.08)]:
        loops = openings + ([ellipse(7.35, n=70) + [3.0, 0]] if label == "bottom" else [])
        k.part(
            body,
            "2100 " + label,
            "rim_steel",
            extrusion(rounded(37.0, 45.0, 5.0, 10), w, loops),
            [x, u, 0],
            UP.T,
            "mechanism",
        )
        k.box(body, "case " + label, [x, u, 0], [w, 37.0, 45.0], zone="mechanism")
    for j in [-1, 1]:
        piece(k, body, "bridge " + str(j), [x0 + 6.36, u, j * 16.88], [5.12, 36.94, 11.17])
        for i in [-1, 1]:
            k.part(
                body,
                "fastener" + str((i, j)),
                "usb_steel",
                turn([(-1.61, 1.65), (-0.14, 1.65), (0.01, 3.23), (0.36, 3.23), (0.61, 2.86)], 48),
                [x0 + 10, u + i * 13, j * 17.5],
                zone="mechanism",
            )
    piece(k, body, "inboard shell", [x0 + 6.36, -16.81, 0], [5.12, 9.32, 22.71])
    k.part(
        "rotor",
        "drive spigot",
        "rim_steel",
        turn([(depth - 0.74, 2.411), (x0 + 4.39, 2.411)], 48),
        zone="mechanism",
    )
    # Keep an overlap with the case at full extension. The exit plane is
    # +15.5. The tip is at +22.5 when locked and +15.5 when retracted.
    piece(k, "bolt", "2100 bolt", [BOLT_X, 12.5, 0], [3.5, 20.0, 21.5], "stop", "nickel")
    k.dims.update(
        bolt_projection=TRAVEL,
        case_dims=[37.0, 45.0, 10.0],
        plate=[12.0, 55.0, 0.8],
        opening=[5.0, 25.0],
        screw_pitch=[26.0, 35.0],
        movement="linked_slide",
        unlock_deg=90.0,
    )


def cam(k, depth, zhi):
    body = "rotor"
    # In its locked position the cam lies across the shelf of the catch.
    outline = rounded(42, 19, 9.49, 24) + [13.0, 0.0]
    slot = rounded(7.2, 5.5, 2.4, 12)
    k.part(
        body,
        "C-334 stopper plate",
        "warm_trim",
        extrusion(outline, 2.3, [slot, slot[:, ::-1] + [25.74, 0]]),
        [CAM_X, 0, 0],
        UP.T,
        "stop",
    )
    # Approximate rounded ends by a rectangular middle and convex strips.
    k.box(body, "cam web", [CAM_X, 13.0, 0], [2.3, 23.0, 19.0], zone="stop")
    for j in [-1, 1]:
        for i, (a, b, h) in enumerate(
            [
                (11.5, 14.01, 9.5),
                (14.01, 16.6, 9.1),
                (16.6, 18.82, 8.01),
                (18.82, 20.11, 6.05),
                (20.11, 20.81, 4.03),
                (20.81, 21.0, 1.9),
            ]
        ):
            k.box(
                body,
                f"cam {j} {i}",
                [CAM_X, 13 + j * (a + b) * 0.5, 0],
                [2.3, b - a, 2 * h],
                zone="stop",
            )
    k.part(
        body,
        "C-334 pivot",
        "rim_steel",
        turn([(depth - 0.68, 2.6), (27.62, 2.6)], 56),
        zone="mechanism",
    )
    k.part(
        body,
        "retaining screw",
        "nickel",
        turn([(26.94, 4.21), (27.4, 4.21), (27.51, 3.64), (31.4, 3.64), (32, 3.44)], 56),
        zone="mechanism",
    )
    k.part(
        "lock",
        "retaining nut",
        "usb_steel",
        turn([(14.56, 10.84), (19.03, 10.84), (19.03, 10.13), (14.56, 10.13)], 6, True),
        zone="mechanism",
    )
    # The lip and upright are attached to the lid. Neither moves the cam.
    top = zhi - LID_GAP
    # A pierced, folded keeper with a radiused return. The long web has a
    # lightening slot, so its two side ribs get independent collision solids.
    holes = [ellipse(1.72, n=26) + [1.8, 3.31 * s] for s in [-1, 1]]
    k.part(
        "lid",
        "catch foot",
        "hinge_brass",
        extrusion(rounded(12.2, 11.9, 1.83), 1.66, holes),
        [26.28, 26.0, top - 0.83],
        zone="strike",
    )
    k.box("lid", "catch foot", [26.28, 26.0, top - 0.83], [12.2, 11.9, 1.66], zone="strike")
    bottom = -10.42
    h = top - 1.66 - bottom
    middle = bottom + h / 2
    cut = rounded(5.30, 25.0, 2.63, 14)
    k.part(
        "lid",
        "catch stem",
        "hinge_brass",
        extrusion(rounded(11.9, h, 0.48, 6), 1.72, [cut]),
        [31.52, 26.0, middle],
        UP.T,
        "strike",
    )
    for s in [-1, 1]:
        k.box(
            "lid",
            "catch rail " + str(s),
            [31.52, 26.0 + s * 4.30, middle],
            [1.72, 3.30, h],
            zone="strike",
        )
        k.box(
            "lid",
            "catch end " + str(s),
            [31.52, 26.0, middle + s * (h + 25.0) / 4],
            [1.72, 5.30, (h - 25.0) / 2],
            zone="strike",
        )
    piece(k, "lid", "catch lip", [27.03, 26.0, -11.64], [7.26, 11.9, 2.44], "strike", "hinge_brass")
    radius = 1.70
    a = np.linspace(-np.pi / 2, 0, 13)
    q = [30.66, bottom]
    bend = np.vstack([q, q + radius * np.column_stack([np.cos(a), np.sin(a)])])
    k.part(
        "lid",
        "catch fold",
        "hinge_brass",
        extrusion(bend, 11.87),
        [0, 26.0, 0],
        rot("x", 90),
        "strike",
    )
    k.dims.update(
        cam_width=19.0,
        cam_thickness=2.3,
        cam_long_end=34.0,
        cam_short_end=8.0,
        movement="rotary_cam",
        unlock_deg=90.0,
    )
