"""Free standing panelled cupboard in the reference door and lock frames."""

from artkit import (
    bead,
    disc,
    ellipse,
    extrude,
    frame,
    paint,
    perforate,
    rounded,
    screw,
    slab,
    tube,
)
from cabinet_drawing import (
    AXIS,
    BOW,
    BOW_HOLE,
    BOW_R,
    DEPTH,
    DRIVE,
    PIN_X,
    PIN_Z,
    PLATES,
    SLIDE_X,
    THICK,
    bit_runs,
)

F = (90.0, 0.0, 180.0)
G = (90.0, 0.0, 0.0)
BRASS = "entry bronze"
BRIGHT = "entry key"
IRON = "entry steel"
DARK = "entry recess"
LONG = "oiled oak"
END = "oak rail"


def finishes():
    for name, tint, skew in [
        (LONG, (0.81, 0.68, 0.54), (1.7, 1.46, 0.33)),
        (END, (0.84, 0.704, 0.566), (0.48, 1.84, 1.26)),
    ]:
        paint(
            name, tint, 0.414, grain=0.046, scale=680.0, texture="plywood", stretch=skew, coat=0.14
        )
    paint(
        "door inset",
        (0.731, 0.57, 0.441),
        0.487,
        grain=0.048,
        scale=754.0,
        texture="plywood",
        stretch=(1.85, 1.7, 0.64),
        coat=0.19,
    )
    paint(BRIGHT, "d1af73", 0.27, 0.84, grain=0.012, scale=0.38, coat=0.17, anisotropy=0.26)
    paint(BRASS, "88663f", 0.33, 0.83, grain=0.026, scale=0.29, coat=0.13)
    paint(IRON, "afaba0", 0.297, 0.9, grain=0.011, scale=0.33, anisotropy=0.28)
    paint(DARK, "221f19", 0.47, 0.31, grain=0.024, scale=0.47)


def case():
    base = frame("carcase")
    slab(base, LONG, (0.0, -149.2, 301.5), (355.6, 6.4, 441.0), 0.78, 0.51)
    for side in (-1, 1):
        # The ends of the bolts fit through these jamb pockets.
        for a, b in ((0.0, AXIS - 6.0), (AXIS + 6.0, 522.0)):
            slab(base, LONG, (side * 184.15, -76.2, (a + b) / 2), (12.7, 152.4, b - a), 1.25, 0.38)
        for u, v in ((-152.4, DRIVE - 2.53), (DRIVE + 2.53, 0.0)):
            slab(base, LONG, (side * 184.15, (u + v) / 2, AXIS), (12.7, v - u, 12.0), 0.82, 0.33)
        # Side fluting and a small bronze strike plate set into the frame.
        slab(base, DARK, (side * 184.15, 0.057, 239.0), (1.8, 0.25, 436.0), 0.064, 0.055)
        for z in (AXIS - 12.0, AXIS + 12.0):
            slab(base, BRASS, (side * 178.0, DRIVE, z), (1.02, 14.6, 8.0), 0.47, 0.21)
    for z in (74.9, 245.0, 389.0):
        slab(base, END, (0.0, -89.0, z + 6.35), (355.6, 114.0, 12.7), 0.69, 0.66)
    slab(base, LONG, (55.35, -89.0, 238.3), (12.7, 114.0, 301.4), 0.6, 0.58)
    slab(base, END, (0.0, -72.5, 525.21), (416.0, 165.0, 6.42), 1.41, 0.77)
    slab(base, END, (0.0, -72.5, 531.52), (383.0, 155.5, 6.34), 1.36, 1.08)
    for z in (143.0, 456.0):
        for i in range(5):
            p = base if i % 2 == 0 else frame("door")
            disc(p, BRASS, (-177.45, 1.8, z + 9.3 * (i - 2)), 3.14, 9.23, 0.21)
        for s in (-1, 1):
            disc(base, BRIGHT, (-177.45, 1.8, z + 23.85 * s), 3.33, 1.58, 0.56)


def leaf():
    d = frame("door")
    for s in (-1, 1):
        slab(d, LONG, (151.5 * s, -9.525, 304.8), (50.0, 19.05, 431.8), 1.35, 0.84)
    slab(d, END, (0.0, -9.525, 495.3), (253.0, 19.05, 50.8), 1.0, 0.79)
    perforate(
        d,
        END,
        (0.0, -9.525, AXIS),
        rounded(0, 0, 253.0, 63.5, 0.87),
        [ellipse(0, 0, 8.5, 8.5, 80)],
        19.05,
        0.36,
        F,
    )
    slab(d, "door inset", (0.0, -11.25, 311.15), (253.0, 8.8, 317.5), 0.89, 1.1)
    # Bevel into the floating panel. The moulding hides the construction joints.
    slab(d, LONG, (0.0, -8.2, 311.15), (234.0, 11.0, 298.5), 2.83, 3.64)
    for s in (-1, 1):
        slab(d, END, (0.0, -2.42, 311.15 + s * 157.8), (250.0, 4.86, 3.76), 1.07, 1.32)
        slab(d, LONG, (s * 125.34, -2.43, 311.15), (3.6, 4.84, 313.7), 1.03, 1.12)
    for z in (132.0, 208.0):
        disc(d, BRASS, (150.0, 1.3, z), 8.3, 2.6, 0.94, F)
        disc(d, BRASS, (150.0, 11.1, z), 4.0, 22.0, 0.58, F)
        bead(d, BRIGHT, (150.0, 3.3, z), 4.45, 0.76, F)
    disc(d, BRASS, (150.0, 22.0, 170.0), 5.0, 82.0, 1.18)
    for z in (139.0, 201.0):
        bead(d, BRIGHT, (150.0, 22.0, z), 4.98, 0.32)


def hardware():
    fixed = frame("escutcheon")
    # Escutcheon and guide have a real open slit through the front plate.
    outline = rounded(0.0, 0.0, 43.0, 24.0, 10.5)
    perforate(
        fixed, BRASS, (0.0, 0.42, 0.0), outline, [ellipse(0, 0, 8.38, 8.38, 70)], 1.04, 0.222, F
    )
    tube(fixed, BRASS, (0.0, -9.15, 0.0), 7.36, 8.45, 20.37, 0.083, F)
    bead(fixed, BRIGHT, (0.0, 1.044, 0.0), 8.6, 0.432, F)
    for x in (-15.1, 15.1):
        screw(fixed, (x, 1.0, 0.0), 1.68, BRIGHT, x * 2, F)

    def rotor(parent, y1, y2, dx, dz, mat):
        perforate(
            parent,
            mat,
            (0.0, (y1 + y2) / 2, 0.0),
            ellipse(0, 0, 7.23, 7.23, 80),
            [rounded(0, 0, 2 * dx, 2 * dz, 0.132)],
            y2 - y1,
            0.093,
            F,
        )

    rotor(frame("guide"), -6.2, 1.0, 4.06, 1.39, IRON)
    rotor(frame("drum"), -DEPTH + 0.04, -DEPTH + 3.08, 4.12, 1.47, BRASS)
    for y in PLATES:
        # Single through-cut silhouette of each internal plate.
        profile = [
            (4.08, 1.48),
            (2.43, 1.48),
            (2.43, 2.83),
            (-2.43, 2.83),
            (-2.43, 1.48),
            (-4.08, 1.48),
            (-4.08, -1.48),
            (-2.43, -1.48),
            (-2.43, -2.83),
            (2.43, -2.83),
            (2.43, -1.48),
            (4.08, -1.48),
        ]
        perforate(fixed, DARK, (0, y, 0), ellipse(0, 0, 7.3, 7.3, 56), [profile], 1.0, 0.024, F)
    for s in (-1, 1):
        slide = frame("bolt" + str(s))
        slab(slide, IRON, (s * 107.05, DRIVE, 0.0), (154.1, 3.04, 8.0), 0.68, 0.4)
        bar = frame("rod" + str(s))
        for x, z in ((PIN_X, PIN_Z), (SLIDE_X, 0.0)):
            disc(bar, BRIGHT, (s * x, DRIVE, z * s), 1.71, 4.0, 0.29, F)
        slab(
            bar,
            BRASS,
            (s * (PIN_X + SLIDE_X) / 2, DRIVE + 0.19, s * PIN_Z / 2),
            (23.0, 1.8, 3.44),
            0.75,
            0.38,
            (0.0, -1.8, 0.0),
        )
    for y in (-19.66, -27.78):
        slab(fixed, BRASS, (0.0, y, 0.0), (124.0, 1.22, 22.6), 0.49, 0.24)
    for z in (-10.94, 10.94):
        slab(fixed, BRASS, (0.0, DRIVE, z), (124.0, 8.0, 1.32), 0.47, 0.27)
    for x in (-54.0, 54.0):
        screw(fixed, (x, -28.4, 0), 1.82, IRON, x * 0.66, G)


def key():
    p = frame("key")
    perforate(
        p,
        BRIGHT,
        (0.0, 0.0, 0.0),
        ellipse(0.0, BOW, BOW_R, BOW_R, 96),
        [ellipse(0, BOW, BOW_HOLE, BOW_HOLE, 64)],
        THICK,
        0.22,
    )
    side = [(w / 2, y) for a, b, w in bit_runs() for y in (a, b)]
    profile = side + [(-x, y) for x, y in reversed(side)]
    extrude(p, BRIGHT, profile, THICK - 0.032, (0, 0, 0), 0.077)
    for sign in (-1, 1):
        bead(p, BRASS, (0.0, BOW, sign * 1.169), 10.84, 0.113)
        bead(p, BRIGHT, (0.0, BOW, sign * 1.168), 7.21, 0.091)


def build():
    finishes()
    case()
    leaf()
    hardware()
    key()
