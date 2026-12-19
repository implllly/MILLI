"""Life-size enclosures. Local X points into the lock, Z points up, units mm."""

from . import keeper
from .joinery import WOOD, cupboard_hinge, flat_head, key_panel, timber
from .modelkit import UP, I, bezel, ellipse, extrusion, rot, rounded, turn

OAK = "white_oak"
SEAT = -51.84
PINS = (65.0, 253.0)
PITCH = 32.0


def _pull(k):
    # Front rosette and spun, hollow-backed knob. The free key can be lifted
    # past it while remaining clear of the escutcheon above.
    z = -52.1
    p = [0.0, 0.0, z]
    plate = [
        (-0.24, 7.41),
        (-0.11, 9.53),
        (0.21, 10.29),
        (0.61, 10.55),
        (1.08, 10.58),
        (1.51, 10.59),
        (1.79, 10.99),
        (2.17, 11.0),
        (2.17, 2.42),
        (-0.24, 2.42),
    ]
    k.part("lock", "knob rose", "pull_bronze", turn(plate, 84, True), p, zone=WOOD)
    k.part(
        "lock",
        "burnished rim",
        "hinge_brass",
        turn(
            [
                (0.81, 10.54),
                (0.96, 10.69),
                (1.14, 10.71),
                (1.25, 10.54),
                (1.25, 10.43),
                (0.81, 10.43),
            ],
            84,
            True,
        ),
        p,
        zone=WOOD,
    )
    stock = [
        (-21.32, 1.27),
        (-21.25, 3.4),
        (-20.92, 6.6),
        (-20.27, 9.54),
        (-19.68, 10.69),
        (-19.02, 11.29),
        (-18.31, 11.53),
        (-16.17, 11.53),
        (-15.56, 11.2),
        (-15.04, 10.6),
        (-14.44, 8.27),
        (-13.65, 6.51),
        (-12.49, 5.17),
        (-10.78, 4.44),
        (-8.07, 4.12),
        (-5.66, 4.26),
        (-3.56, 4.73),
        (-2.54, 5.85),
        (-2.03, 6.21),
        (-1.09, 6.27),
        (-0.53, 5.98),
        (-0.37, 4.78),
        (0.25, 4.69),
    ]
    k.part("lock", "turned handle", "hinge_brass", turn(stock, 96), p, zone=WOOD)
    k.cylinder("lock", "grip face", [-17.96, 0, z], 11.38, 6.31, I, WOOD, 0.478)
    k.cylinder("lock", "grip stem", [-7.38, 0, z], 4.58, 14.94, I, WOOD, 0.478)
    k.cylinder("lock", "grip seat", [1, 0, z], 10.54, 2.34, I, WOOD)
    flat_head(k, "lock", "retaining head", [24.33, 0, z], I, 1.6, 18.0, "pin_steel")


def _door(k, mid, ylo, base, head):
    # Face fitted into the reveals between the top and bottom boards. Only
    # the latch stile is bored; no invisible collider spans the opening.
    outer_w = 304.76
    low = base + 1.73
    high = head - 1.68
    h = high - low
    z = (low + high) * 0.5
    stile = 54.0
    center = outer_w - 2 * stile
    x = 2.172
    t = keeper.DOOR_INNER - x
    y_offset = (outer_w - stile) / 2
    key_panel(
        k,
        "latch stile",
        mid + y_offset,
        z,
        stile,
        h,
        x,
        t,
        OAK,
        k.dims["shell_diameter"] / 2 + 0.287,
    )
    timber(
        k,
        "lock",
        "hinge stile",
        [x + t / 2, mid - y_offset, z],
        [stile, h, t],
        OAK,
        r=1.48,
        bevel=0.68,
        R=UP.T,
    )
    for label, a, b in [("bottom rail", low, low + 46.18), ("head rail", high - 38.6, high)]:
        timber(
            k,
            "lock",
            label,
            [x + t / 2, mid, (a + b) / 2],
            [center - 0.19, b - a, t],
            OAK,
            r=0.79,
            bevel=0.56,
            R=UP.T,
        )
    bottom = low + 46.18
    top = high - 38.6
    face_h = top - bottom
    where = [0, mid, (bottom + top) / 2]
    # Loose panel sits well behind the mitred moulding. Only the face and
    # inside bevel change their sheen as the door swings toward the window.
    timber(
        k,
        "lock",
        "floating field",
        [14.25, *where[1:]],
        [center - 0.12, face_h - 0.12, 8.64],
        "oak_panel",
        r=0.56,
        bevel=0.36,
        R=UP.T,
    )
    profile = [
        (x + 0.72, 0.0),
        (x + 0.43, 0.59),
        (x + 0.47, 1.49),
        (x + 0.73, 1.97),
        (x + 1.23, 2.23),
        (x + 1.53, 2.76),
        (x + 1.61, 3.17),
        (x + 1.71, 3.47),
        (x + 5.77, 8.93),
        (x + 6.09, 9.19),
        (x + 6.54, 9.36),
        (9.886, 9.36),
        (9.886, 0.0),
    ]
    ring = bezel([(d, center - 2 * q, face_h - 2 * q, 1.24) for d, q in profile], 6, True)
    k.part("lock", "panel bead", OAK, ring, where, zone=WOOD)
    # The wide flat field and the four moulded edges have separate contacts.
    for sign in (-1, 1):
        k.box(
            "lock",
            f"panel return v {sign}",
            [6.93, mid + sign * (center / 2 - 4.47), where[2]],
            [5.98, 8.94, face_h],
            zone=WOOD,
        )
        k.box(
            "lock",
            f"panel return h {sign}",
            [6.93, mid, where[2] + sign * (face_h / 2 - 4.47)],
            [5.98, center - 17.88, 8.94],
            zone=WOOD,
        )
    hinge = [25.88, ylo - 1.94, z]
    for s in (-1, 1):
        cupboard_hinge(k, hinge[0], hinge[1], z + s * 85.36, s)
    _pull(k)
    keeper.deadbolt(k, k.dims["shoulder"] + 1.43)
    k.dims.update(hinge_at=hinge, stile=stile, panel_width=center, face_clearance=[1.73, 1.68])


def _sides(k, D, mid, lo, base, head):
    # Shelf pin holes have blind bottoms rather than dots on the texture.
    inner = keeper.SIDE_Y
    bottom = base
    height = head - bottom
    center = (head + bottom) / 2
    first = 27.43
    depth = D - first
    socket = [(x, SEAT + PITCH * i) for x in PINS for i in (-1, 0, 1, 2, 3)]
    holes = [ellipse(4.98, n=28) + [x, z] for x, z in socket]
    keeper.strike_side(k, D, height, center, bores=holes)
    shape = rounded(depth, height, 1.01, 6) + [(D + first) / 2, center]
    k.part(
        "cabinet",
        "hinge side inner",
        OAK,
        extrusion(shape, 7.48, holes),
        [0, lo + 14.166 - 3.74, 0],
        rot("x", 90),
        WOOD,
    )
    timber(
        k,
        "cabinet",
        "hinge side outer",
        [(D + first) / 2, lo + 3.343, center],
        [depth, 6.686, height],
        OAK,
        r=0.62,
        bevel=0.29,
        contact=False,
    )
    k.box(
        "cabinet",
        "hinge side",
        [(D + first) / 2, lo + 7.083, center],
        [depth, 14.166, height],
        zone=WOOD,
        mu=0.54,
    )
    for s in [-1, 1]:
        y = inner if s > 0 else lo + 14.166
        R = rot("z", -90 * s)
        for i, (x, z) in enumerate(socket):
            if z == SEAT:
                profile = [
                    (-6.81, 2.35),
                    (-0.07, 2.436),
                    (0.04, 3.43),
                    (0.74, 3.43),
                    (0.84, 2.56),
                    (8.53, 2.51),
                    (8.67, 2.25),
                ]
                k.part(
                    "cabinet",
                    f"support peg {s} {i}",
                    "pin_steel",
                    turn(profile, 42),
                    [x, y, z],
                    R,
                    WOOD,
                )
            else:
                k.part(
                    "cabinet",
                    f"socket {s} {i}",
                    "oak_edge",
                    turn([(-7.48, 2.47), (-7.31, 2.47)], 24),
                    [x, y, z],
                    R,
                    WOOD,
                )
    timber(
        k,
        "cabinet",
        "adjustable shelf",
        [(38.14 + D - 9.8) / 2, mid, SEAT + 2.53 + 6.45],
        [D - 9.8 - 38.14, 279.68, 12.90],
        "oak_panel",
        r=0.92,
        bevel=0.74,
    )
    timber(
        k,
        "cabinet",
        "shelf edge",
        [37.03, mid, SEAT + 2.53 + 6.45],
        [2.17, 279.6, 12.94],
        OAK,
        r=0.96,
        bevel=0.65,
    )
    for i in [-1, 1]:
        # Two adjacent back panels with a fine centre joint.
        timber(
            k,
            "cabinet",
            "back " + str(i),
            [D - 4, mid + i * 70.416, center],
            [8.0, 140.76, height - 0.08],
            "oak_panel",
            r=0.48,
            bevel=0.31,
        )


def furnish(k):
    if k.product == "chest":
        from .keepsake import furnish as box

        return box(k)
    if k.product != "cabinet":
        raise ValueError(k.product)
    D, W, H = 303.0, 310.0, 288.0
    zlo, zhi = -156.0, 132.0
    mid = keeper.SIDE_Y + 14.166 - W * 0.5
    ylo = mid - W / 2.0
    base = zlo + 20.4
    head = zhi - 14.24
    fixed = "cabinet"
    # A recessed oak bottom and a single projecting top. The sole takes
    # gravity directly. Neither an artificial riser nor a world weld is used.
    timber(
        k,
        fixed,
        "toe inset",
        [(14.61 + D - 6.0) / 2, mid, zlo + 3.11],
        [D - 20.61, W - 16.53, 6.22],
        "oak_edge",
        r=2.75,
        bevel=1.04,
    )
    timber(
        k,
        fixed,
        "bottom board",
        [(0.05 + D) / 2, mid, base - 7.09],
        [D - 0.05, W + 3.6, 14.18],
        OAK,
        r=2.44,
        bevel=1.36,
    )
    timber(
        k,
        fixed,
        "upper shadow rail",
        [(D + 4.14) / 2, mid, head + 0.875],
        [D - 4.14, W, 1.75],
        "oak_edge",
        r=0.86,
        bevel=0.39,
    )
    timber(
        k,
        fixed,
        "top",
        [(D - 1.3) / 2, mid, zhi - 6.245],
        [D + 1.3, W + 7.4, 12.49],
        OAK,
        r=3.1,
        bevel=1.94,
    )
    _sides(k, D, mid, ylo, base, head)
    _door(k, mid, ylo, base, head)
    k.dims.update(
        interior_mm=([keeper.DOOR_INNER, ylo + 14.166, base], [D - 8.0, keeper.SIDE_Y, head]),
        lock_height=-zlo,
        lock_offset=-mid,
        furniture=(D, W, H),
        shelf_pin_pitch=PITCH,
        wood="European oak veneer",
        wood_reference="Foster 1910, fig. 194 (adapted)",
    )
