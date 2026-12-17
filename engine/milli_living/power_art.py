"""Reform R2 and R3 exteriors adapted from MNT Research, CC BY-SA 4.0.
Measured datums and distinction between casework and small detail in power_assets.
All dimensions in millimetres. XYZ frame conventions match laptop_power.py.
"""

from math import degrees

from artkit import (
    bead,
    disc,
    ellipse,
    frame,
    group,
    lathe,
    paint,
    perforate,
    relief,
    rounded,
    screw,
    slab,
    tube,
    typeface,
    wire,
)
from mathutils import Quaternion, Vector

CABLE = None

AX = (0, 90, 0)
PANEL = (90, 0, 90)  # local X along +Y, local Y up, local Z into PC
A, B = -34.18, 171.34
Z = -(1.18 + (11.685 - 10.922) / 2 + 6.604)
H = Z + 29.0


def keys(pc):
    # PG1350 positions on the keyboard PCB in mm from the source drawing.
    r0 = [17.5 + 18.6 * i for i in range(13)] + [263.8]
    r2 = [22.0] + [45.1 + 18.6 * i for i in range(13)]
    runs = [
        (r0, "Esc F1 F2 F3 F4 F5 F6 F7 F8 F9 F10 F11 F12 O"),
        (r0, "` 1 2 3 4 5 6 7 8 9 0 - = Back"),
        (r2, "Tab Q W E R T Y U I O P [ ] \\"),
        (r0, "Ctrl A S D F G H J K L ; ' # Enter"),
        (r2, "Shift Z X C V B N M , . / Shift ^ Del"),
        (
            [22.0, 49.85, 77.7, 105.55, 128.8, 147.4, 170.6, 193.9, 212.5, 231.1, 249.7, 268.3],
            "Fn Alt Super _ _ _ _ Alt Ctrl < v >",
        ),
    ]
    slab(pc, "io well", (145.0, A + 71.5, H - 0.24), (277.0, 107.0, 0.8), 2.0, 0.22)
    for j, (row, characters) in enumerate(runs):
        for i, (x, letter) in enumerate(zip(row, characters.split())):
            y = A + 27.5 + 17.6 * j
            wide = (x in (22.0, 263.8)) or (j == 5 and i in (1, 2, 3, 6))
            k = "r2 modifiers" if len(letter) > 1 else "r2 key"
            slab(
                pc, k, (288.0 - x, y, H + 1.74), (26.4 if wide else 17.15, 16.24, 3.52), 1.71, 0.69
            )
            if letter != "_":
                typeface(
                    pc,
                    letter,
                    "r2 ink",
                    (288.0 - x, y, H + 3.525),
                    4.4 if len(letter) == 1 else 3.46,
                    (0, 0, 180),
                    weight=0.045,
                )
    # Five-key trackball assembly. Ball Ø25 mm per the original BOM.
    y = B - 37.0
    slab(pc, "io well", (145, y + 3, H + 0.09), (75.0, 51.2, 0.61), 4.0, 0.2)
    for x in (-24.705, 24.705):
        slab(pc, "r2 key", (145 + x, y - 9.0, H + 1.43), (17.6, 25.6, 3.5), 4.0, 0.82)
    for x in (-23.0, 0.0, 23.0):
        slab(pc, "r2 key", (145 + x, y + 15.7, H + 1.43), (21.35, 16.0, 3.5), 2.0, 0.82)
    tube(pc, "r2 alloy", (145, y - 10, H + 1), 12.33, 14.57, 3.0, 0.4)
    relief(pc, "r2 ball", (145, y - 10, H - 2.31), (12.5,) * 3)


def panel(pc):
    # Side plate with the J1 cutout, RJ45, audio and card openings.
    holes = [
        rounded(0, -1.143, 9.599, 11.685, 0.21),
        rounded(16.99, -1.51, 18.49, 11.88, 0.4),
        ellipse(36.34, 1.5, 3.105, 3.105),
        rounded(60.99, 2.85, 30.12, 3.84, 0.38),
    ]
    perforate(
        pc,
        "r2 sheet",
        (0.47, 0, 0),
        rounded(44.4, 1.24, 124.28, 18.9, 0.41),
        holes,
        0.9,
        0.075,
        PANEL,
    )
    for y in (-15.57, 104.39):
        screw(pc, (-0.01, y, 1.5), 1.53, "r2 alloy", 38.0, (0, -90, 0))
    for y, z, d, h in [(16.99, -1.51, 18.43, 11.82), (60.99, 2.85, 30.0, 3.8)]:
        slab(pc, "io well", (1.33, y, z), (0.6, d, h), 0.2, 0.07)
    tube(pc, "io well", (1.0, 36.34, 1.5), 1.84, 3.09, 2.2, 0.09, AX)
    tube(pc, "r2 nickel", (0.07, 36.34, 1.5), 1.78, 2.42, 0.41, 0.04, AX)
    disc(pc, "io well", (2.31, 36.34, 1.5), 2.0, 0.22, rot=AX)
    for i in range(8):
        slab(pc, "r2 copper", (0.92, 13.48 + i, -4.63), (0.26, 0.38, 1.68), 0.09, 0.04)
    for y in (10.99, 22.99):
        slab(pc, "r2 green", (0.89, y, 2.29), (0.41, 2.81, 1.47), 0.11, 0.05)
    # Keep the annular throat and the gap around the pin open.
    perforate(
        pc,
        "io well",
        (1.68, 0, 0),
        rounded(0, -1.14, 9.57, 11.66, 0.4),
        [ellipse(0, 0, 3.175, 3.175, 48)],
        1.87,
        0.075,
        PANEL,
    )
    tube(pc, "io well", (4.625, 0, 0), 3.175, 4.42, 9.25, 0.085, AX)
    tube(pc, "r2 nickel", (0.19, 0, 0), 3.18, 3.35, 0.26, 0.045, AX)
    disc(pc, "r2 nickel", (5.509, 0, 0), 0.9652, 7.493, 0.42, AX)
    disc(frame("jack/leaf"), "r2 nickel", (0, 0, 0), 0.78, 1.74, 0.28, (90, 0, 0))
    typeface(pc, "DC IN", "r2 ink", (-0.04, 0, 6.26), 1.64, (90, 0, -90), weight=0.018)


def type_c_panel(pc):
    # R3 side plate. All positions relative to the physical J12 centre.
    holes = [
        rounded(0.0, 0.0, 9.01, 3.553, 0.7),
        rounded(16.5005, -4.06, 17.405, 10.90544, 0.19),
        ellipse(36.519, -0.9395, 3.1, 3.1),
        rounded(60.9505, 0.13434, 26.711, 3.31056, 0.19),
    ]
    perforate(
        pc,
        "r2 sheet",
        (0.5, 0, 0),
        rounded(43.94, -1.0095, 124.28072, 18.60, 0.49),
        holes,
        1.0,
        0.04,
        PANEL,
    )
    for y in (-16.048, 103.929):
        screw(pc, (-0.01, y, -0.485), 1.24, "r2 alloy", 32.0, (0, -90, 0))
    for y, z, d, h in [(16.5005, -4.06, 17.41, 10.92), (60.9505, 0.134, 26.72, 3.32)]:
        slab(pc, "io well", (1.33, y, z), (0.6, d, h), 0.13, 0.07)
    tube(pc, "io well", (1.0, 36.519, -0.9395), 1.84, 3.09, 2.2, 0.09, AX)
    tube(pc, "r2 nickel", (0.07, 36.519, -0.9395), 1.78, 2.42, 0.41, 0.04, AX)
    disc(pc, "io well", (2.31, 36.519, -0.9395), 2.0, 0.22, rot=AX)
    for i in range(8):
        slab(pc, "r2 copper", (0.92, 13.0 + i, -7.18), (0.26, 0.38, 1.68), 0.09, 0.04)
    for y in (10.5, 22.5):
        slab(pc, "r2 green", (0.89, y, -0.36), (0.41, 2.81, 1.47), 0.11, 0.05)
    perforate(
        pc,
        "r2 nickel",
        (3.4025, 0.0, 0.0),
        rounded(0, 0, 8.94, 3.16, 1.25),
        [rounded(0, 0, 8.34, 2.56, 0.95)],
        4.805,
        0.037,
        PANEL,
    )
    slab(pc, "io well", (5.96, 0, 0), (0.31, 8.75, 3.16), 0.1, 0.033)
    slab(pc, "io well", (5.2325, 0, 0), (1.145, 6.59, 1.20), 0.15, 0.06)
    slab(pc, "io well", (3.22, 0.0, 0.0), (2.88, 6.39, 0.60), 0.124, 0.086)
    for sign in (-1, 1):
        for i in range(12):
            slab(
                pc,
                "r2 copper",
                (3.34, 0.5 * i - 2.75, 0.324 * sign),
                (2.62, 0.25, 0.05),
                0.046,
                0.012,
            )
    typeface(pc, "PD", "r2 ink", (-0.04, 0, 4.2), 1.75, (90, 0, -90), weight=0.018)


def type_c_grip(lead):
    # Rounded shell made with a true through opening. Both ends can be seen.
    slab(lead, "pd ceramic", (-9.5, 0, 0), (12.0, 7.0, 19.0), 3.49, 0.47, PANEL, 12)
    disc(lead, "pd cuff", (-21.5, 0, 0), 2.90, 5.0, 0.32, AX)
    bead(lead, "pd cuff", (-19.36, 0.0, 0.0), 2.79, 0.17, AX)
    perforate(
        lead,
        "r2 nickel",
        (3.325, 0.0, 0.0),
        rounded(0.0, 0.0, 8.25, 2.4, 1.199, 15),
        [rounded(0.0, 0.0, 7.75, 1.9, 0.949, 15)],
        6.65,
        0.031,
        PANEL,
    )
    for sign in (-1, 1):
        slab(lead, "io well", (3.185, 0.0, sign * 0.78), (6.37, 6.18, 0.33), 0.123, 0.045)
        for i in range(12):
            slab(
                lead,
                "r2 copper",
                (4.32, 0.5 * i - 2.75, 0.57 * sign),
                (3.86, 0.22, 0.12),
                0.064,
                0.031,
            )
        disc(frame(f"plug/contact{sign}"), "r2 copper", (0, 0, 0), 0.355, 5.5, 0.23, (90, 0, 0))
    # Ferrule seam follows the jacket circumference.
    bead(lead, "pd cuff", (-23.65, 0, 0), 2.79, 0.08, AX)


def body(spec):
    port = frame("notebook")
    usb = spec["notebook"] == "reform-r3"
    pc = group(port, "Main box", (0.0, -0.45972, -3.324)) if usb else port
    y = (A + B) / 2
    # Leave an open rebate down the right side of the main box.
    slab(pc, "r2 alloy", (150.0, y, Z + 14.5), (280.0, 205.52, 29.0), 3.7, 0.93)
    for a, b in [(A, -17.74), (106.54, B)]:
        slab(pc, "r2 alloy", (6.0, (a + b) / 2, Z + 14.5), (12.0, b - a, 29.0), 2.1, 0.77)
    for z, h in [(Z + 0.58, 1.16), (Z + 24.5, 9.0)]:
        slab(pc, "r2 alloy", (5.3, 44.4, z), (10.6, 124.28, h), 0.33, 0.17)
    slab(pc, "io well", (9.78, 44.4, Z + 10.6), (0.98, 124.18, 18.86), 0.22, 0.13)
    for x in (14, 276.0):
        for py in (A + 13.0, B - 13.0):
            disc(pc, "r2 foot", (x, py, Z - 1.75), 6.35, 3.5, 0.85)
    slab(pc, "r2 sheet", (145.0, y, H - 0.02), (281.0, 198.0, 0.24), 3.0, 0.056)
    slab(pc, "r2 alloy", (145.0, A + 73.0, H + 0.12), (280.6, 139.33, 0.41), 1.37, 0.095)
    for x in (38.0, 252.0):
        disc(pc, "r2 alloy", (x, A + 6, H + 1), 5.69, 34.3, 0.68, AX)
        for dx in (-12.0, 12.0):
            tube(pc, "r2 sheet", (x + dx, A + 6, H + 1), 5.44, 5.88, 2.0, 0.15, AX)
    lid = group(pc, "Display hinge", (145.0, A + 6.0, H + 1.0), (degrees(spec["lid"]), 0, 0))
    slab(lid, "r2 alloy", (0, 102.76, 0), (290.0, 205.52, 13.393), 4.0, 1.58)
    slab(lid, "r2 key", (0, 105.0, -6.63), (285.0, 193.0, 0.52), 2.24, 0.18)
    slab(lid, "r2 screen", (0, 107.2, -6.928), (276.48, 155.52, 0.28), 0.76, 0.09)
    for x in (-138.7, 138.7):
        for py in (13.0, 196.5):
            screw(lid, (x, py, -6.9), 1.78, "r2 modifiers", 17.0, (180, 0, 0))
    if usb:
        type_c_panel(port)
    else:
        panel(pc)
    keys(pc)


def cord(spec):
    global CABLE
    lead = frame("lead")
    usb = spec["notebook"] == "reform-r3"
    if usb:
        type_c_grip(lead)
    else:
        lathe(
            lead,
            "r2 rubber",
            (0, 0, 0),
            [(1.83, -28.0), (3.48, -28.0), (5.0, -10.0), (4.0, -0.22), (3.76, 0.0), (1.83, 0.0)],
            0.17,
            AX,
        )
        for i in range(6):
            x = -26.2 + 2.42 * i
            bead(lead, "r2 rubber", (x, 0, 0), 3.5 + (28.0 + x) / 12.0, 0.19, AX)
        tube(lead, "r2 nickel", (4.5, 0, 0), 1.05, 2.75, 9.0, 0.083, AX)
        tube(lead, "io well", (10.0, 0, 0), 1.05, 2.75, 2.0, 0.12, AX)
        tube(lead, "r2 copper", (9.5, 0, 0), 1.05, 1.13, 2.7, 0.011, AX)
    path = wire(
        None,
        "pd cord" if usb else "r2 cable",
        [(-24 * i, 0.0, 0.0) for i in range(spec["links"] + 1)],
        2.0,
        segments=7,
    )
    CABLE = path.data.splines[0].bezier_points


def update(poses):
    # In Blender coordinates the link poses already have SI units. Pass
    # the smooth outer skin through every physical cable junction.
    for i in range(len(CABLE) - 1):
        pos, quat = poses[f"flex/{i}"]
        CABLE[i].co = pos
    CABLE[-1].co = Vector(pos) + Quaternion(quat) @ Vector((-0.024, 0.0, 0.0))


def build(spec):
    for name, col, r, metal in [
        ("r2 alloy", "303338", 0.36, 0.78),
        ("r2 sheet", "24272b", 0.42, 0.53),
        ("r2 nickel", "aeafa9", 0.255, 0.94),
        ("r2 copper", "ae8047", 0.28, 0.87),
        ("r2 foot", "79766f", 0.53, 0.05),
        ("r2 rubber", "222224", 0.56, 0.0),
        ("r2 cable", "1a1b1c", 0.44, 0.0),
        ("io well", "08090a", 0.56, 0.0),
        ("r2 key", "27272a", 0.44, 0.0),
        ("r2 modifiers", "353738", 0.46, 0.0),
        ("pd ceramic", "edece5", 0.34, 0.0),
        ("pd cuff", "deded8", 0.45, 0.0),
        ("pd cord", "e3e1db", 0.43, 0.0),
        ("r2 green", "585f3e", 0.25, 0.23),
    ]:
        paint(name, col, r, metal, grain=0.017, scale=0.136)
    paint("r2 ball", "121213", 0.25, grain=0.009, scale=0.22, coat=0.41)
    paint("r2 screen", "0c1014", 0.173, 0.13, coat=0.24)
    paint("r2 ink", "e2dfd4", 0.39)
    body(spec)
    cord(spec)
