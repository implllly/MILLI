"""Shared notebook body construction, all lengths in millimetres.

Local chassis axes are +x right, +y toward the display hinge, +z up.
The work frame instead follows the connector, with +x pointing into it.
"""

from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from shapely.geometry import Polygon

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
from .power_design import MAC, capsule, socket_apple


@lru_cache(maxsize=256)
def _print(text):
    """Trace closed raised legends from the bundled DejaVu typeface once."""
    face = ImageFont.truetype(
        str(Path(__file__).resolve().parents[1] / "fonts" / "DejaVuSansMono.ttf"), 80
    )
    im = Image.new("L", (int(face.getlength(text)) + 32, 160), 0)
    ImageDraw.Draw(im).text((14, 16), text, font=face, fill=255)
    image = np.array(im)
    curves, depth = cv2.findContours(
        (image > 104).astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE
    )
    paths = []
    for i, c in enumerate(curves):
        if depth[0, i, 3] != -1:
            continue

        def xy(a):
            return cv2.approxPolyDP(a, 1.2, True).reshape(-1, 2) * [1, -1]

        pg = Polygon(xy(c), [xy(curves[j]) for j in range(len(curves)) if depth[0, j, 3] == i])
        if not pg.is_valid:
            pg = pg.buffer(0)
        paths.append(
            extrusion(
                np.asarray(pg.exterior.coords)[:-1],
                1.0,
                [np.asarray(q.coords)[:-1] for q in pg.interiors],
            )
        )
    v, f = joined(paths)
    v[:, :2] = (v[:, :2] - (v[:, :2].max(0) + v[:, :2].min(0)) * 0.5) / 58
    return v, f


def label(text, p, h, angle=0.0):
    v, f = _print(text)
    return orient((v * [h, h, 0.016], f), p, rot("z", angle))


class Notebook:
    def __init__(self, k, w, d, z, feet, port, offset):
        self.k = k
        self.w = w
        self.d = d
        self.z = z
        self.feet = feet
        self.port = port
        self.offset = offset
        self.mac = k.product in MAC
        self.wide = k.product == "p52"
        self.R = I if self.mac else rot("z", 90)
        self.p = np.array([w / 2, -offset, -port] if self.mac else [d / 2, offset, -port])
        k.dims.update(
            chassis=[w, d],
            deck_height=z,
            foot_height=feet,
            inlet_height=port,
            port_from_midline=offset,
            origin=list(self.p),
            chassis_rot=self.R.tolist(),
        )

    def part(self, name, mat, data, p=(0, 0, 0), R=I, z="shell", smooth=33.0):
        if name in (
            "laminated panel",
            "matte LCD",
            "black mask",
            "trackpad",
            "precision pad",
            "display housing",
        ):
            # Keep planar reflection normals split from the first bevel strip.
            smooth = 5.0
        self.k.part("computer", name, mat, data, self.p + self.R @ p, self.R @ R, z, smooth)

    def small(self, name, mat, p, size, e=0.0, b=0.0, R=I, z="shell"):
        self.part(name, mat, slab(size, e, b), p, R, z)

    def collision(self, name, p, dim, R=I, z="shell", mu=0.47):
        self.k.box("computer", name, self.p + self.R @ p, dim, self.R @ R, z, mu)

    def frame(self, depth, clear):
        """Keep the connector void open. A panel box across it would defeat insertion."""
        w, d = (self.d, self.w) if self.mac else (self.w, self.d)
        y0 = (-self.offset if self.mac else self.offset) - w / 2
        bottom = self.feet - self.port
        top = self.z - self.port
        half, h = clear[0] / 2, clear[1] / 2

        def span(name, xs, ys, zs):
            lo, hi = np.array([xs, ys, zs]).T
            self.k.box("computer", name, (lo + hi) * 0.5, hi - lo, zone="shell")

        span("case", (depth, d), (y0, y0 + w), (bottom, top))
        span("fore", (0, depth), (y0, -half), (bottom, top))
        span("aft", (0, depth), (half, y0 + w), (bottom, top))
        span("lower frame", (0, depth), (-half, half), (bottom, -h))
        span("upper frame", (0, depth), (-half, half), (h, top))

    def lid(self):
        a = self.mac
        w = self.w if a else self.w - 0.7
        d = self.d if a else self.d - 3.5
        t = 4.73 if a else 6.53 if self.wide else 6.94
        r = 10.4 if a else 4.37 if self.wide else 3.32
        tilt = rot("x", 77 if a else 74)
        foot = np.array([0, self.d * 0.5 - (5.5 if a else 4.41), self.z + (0.24 if a else 0.85)])
        mid = foot + tilt @ [0, d / 2 - 3.6, 0]

        def item(name, mat, data, p, R=I):
            self.part(name, mat, data, mid + tilt @ p, tilt @ R, "display")

        def rect(name, mat, p, size, c, b=0.0):
            item(name, mat, slab(size, c, b, 12), p)

        rect(
            "display housing",
            "apple_alloy" if a else "tp_lid",
            (0, 0, -0.342),
            (w, d, t - 0.684),
            r,
            1.35,
        )
        self.collision("lid", mid, (w, d, t), tilt, z="display")
        rect(
            "gasket",
            "bezel_black" if a else "tp_shell",
            (0, 0, t / 2 - 0.353),
            (w - 1.61, d - 1.68, 0.72),
            r - 0.58,
            0.23,
        )
        if a:
            rect(
                "black mask",
                "bezel_black",
                (0, 0, t / 2 + 0.003),
                (w - 3.15, d - 3.15, 0.089),
                r - 1.48,
                0.036,
            )
            rect(
                "laminated panel",
                "glass_off",
                (0, 4.55, t / 2 + 0.087),
                (w - 9.55, d - 18.55, 0.119),
                5.93,
                0.046,
            )
            rect(
                "notch",
                "bezel_black",
                (0, d / 2 - 8.44, t / 2 + 0.179),
                (34.0, 8.53, 0.082),
                3.46,
                0.032,
            )
            rect(
                "notch top",
                "bezel_black",
                (0, d / 2 - 5.68, t / 2 + 0.194),
                (34.0, 3.65, 0.087),
                0.9,
                0.018,
            )
        else:
            word = np.array([w * 0.5 - 38.0, d * 0.5 - 26.3, -t * 0.5 - 0.047])
            face = rot("y", 180)
            item("cover mark", "laser", label("ThinkPad", [0, 0, 0], 6.69, 26.0), word, face)
            # Independent typeset lettering. Coloured dot over the i.
            dot = face @ rot("z", 26.0) @ [-8.27, 3.37, 0.042]
            item(
                "cover dot",
                "tp_red",
                turn([(-0.074, 1.02), (0.052, 0.936)], 36),
                word + dot,
                face @ UP,
            )
            item(
                "cover designation",
                "tp_pan",
                label(
                    "Lenovo" if self.wide else "lenovo", [0, 0, 0], 4.21, 90 if self.wide else 0.0
                ),
                [
                    -w * 0.5 + 24.0,
                    -d * 0.5 + 39.24 if self.wide else d * 0.5 - 15.46,
                    -t * 0.5 - 0.041,
                ],
                face,
            )
            fw, fh = (344.21, 193.62) if self.wide else (277.7, 156.18)
            rect(
                "display seal",
                "keyboard_tray",
                (0, 2.0, t / 2 + 0.01),
                (fw + 2.54, fh + 2.54, 0.18),
                1.12,
                0.08,
            )
            rect("matte LCD", "matte_panel", (0, 2.0, t / 2 + 0.112), (fw, fh, 0.094), 0.78, 0.044)
            item(
                "display model",
                "laser",
                label("P52" if self.wide else "X230", (0, 0, 0), 2.27),
                (w / 2 - 19, 6.0 - d / 2, t / 2 + 0.046),
            )
            item(
                "bezel letters",
                "laser",
                label("Lenovo" if self.wide else "lenovo", (0, 0, 0), 3.14),
                (-w / 2 + 28.0, 6.0 - d / 2, t / 2 + 0.046),
            )
            for x in [-w * 0.432, w * 0.432]:
                rect(
                    f"bumper {x}",
                    "black_tpe",
                    (x, d / 2 - 8.5, t / 2 + 0.21),
                    (10.9, 2.51, 0.52),
                    0.96,
                    0.22,
                )
        camera_y = d / 2 - (8.54 if a else 11.04)
        for j, (rr, mat) in enumerate(
            [(2.325, "keyboard_tray"), (1.681, "tungsten"), (1.464, "glass_sensor")]
        ):
            item(
                f"camera {j}",
                mat,
                turn([(-0.047, rr), (0.046, rr)], 48),
                (0, camera_y, t / 2 + 0.244 + 0.069 * j),
                UP,
            )
        for x in [-6.7, 6.7]:
            item(
                f"sensor {x}",
                "glass_sensor",
                turn([(-0.042, 0.74), (0.04, 0.74)], 32),
                (x, camera_y, t / 2 + 0.266),
                UP,
            )
        if a:
            self.part(
                "hinge",
                "bezel_black",
                turn([(-122.0, 3.165), (122.0, 3.165)], 64),
                (0, self.d / 2 - 4.16, self.z - 0.96),
                z="display",
            )
        else:
            for sign in [-1, 1]:
                x = sign * (self.w / 2 - 32.7 if self.wide else self.w / 2 - 23.53)
                data = turn([(-13.0, 4.68), (-12.62, 5.087), (12.62, 5.087), (13.0, 4.68)], 48)
                self.part(
                    f"hinge {sign}",
                    "brushed",
                    data,
                    (x, self.d / 2 - 4.9, self.z + 0.32),
                    z="display",
                )
                self.small(
                    f"hinge foot {sign}",
                    "usb_steel",
                    (x, self.d / 2 - 10, self.z + 0.7),
                    (25.0, 11.9, 2.36),
                    0.87,
                    0.43,
                    z="display",
                )


def _key(width, height, mac):
    """Shallow dished top with rolled shoulders, modelled below the display plane."""
    h = 1.13 if mac else 1.74
    r = 2.985 if mac else 2.06
    rr = min(r, min(width, height) * 0.206)
    rings = []
    for u, z in [
        (0.0, 0.0),
        (0.12, h * 0.58),
        (0.28, h * 0.87),
        (0.46, h * 0.97),
        (0.63, h),
        (0.89, h - 0.014),
        (1.54, h - 0.063),
        (2.31, h - 0.094),
    ]:
        w, d = width - u * 2, height - u * 2
        a = rounded(w, d, min(w * 0.43, d * 0.43, max(rr - u, 0.47)), 5)
        if not mac:
            # Slightly bowed ThinkPad front apron.
            a[:, 1] -= 0.45 * (1.0 - (a[:, 0] / (w / 2)) ** 2) * (-a[:, 1] / (d / 2)).clip(0)
        rings.append(xyz(z, a))
    return orient(loft(rings), R=UP)


def keys(b):
    a = b.mac
    pad = b.wide
    pitch = 18.71 if a else 19.03 if pad else 19.19
    px = pitch
    y0 = 79.55 if a else 86.3 if pad else 65.23
    rowstep = 18.11 if a else 18.83
    left = -14.5 * px * 0.5 if a else (-178.48 if pad else -144.35)
    unit = 14.5 if a else 15.0
    bottom = b.z - (0.956 if a else 1.24)
    legend = bottom + (1.041 if a else 1.647)
    F = [f"F{i}" for i in range(1, 13)]
    row0 = (
        [("esc", 1.5), *F, "touch"]
        if a
        else [("Esc", 1.42), *[(s, 0.87) for s in F], ("Home", 1.0), ("End", 1.0), ("Del", 1.14)]
    )
    rows = [
        row0,
        [*"`1234567890-=", ("delete" if a else "Back", 1.5 if a else 2.0)],
        [("tab", 1.5), *"QWERTYUIOP[]", ("\\", 1.0 if a else 1.5)],
        [("caps", 1.75), *"ASDFGHJKL;'", ("return" if a else "Enter", 1.75 if a else 2.25)],
        [("shift", 2.25), *"ZXCVBNM,./", ("shift", 2.25 if a else 2.75)],
        ["fn", "ctrl", "opt", ("cmd", 1.25), ("", 5.0), ("cmd", 1.25), "opt"]
        if a
        else [("Fn", 1.16), ("Ctrl", 1.25), "Win", "Alt", ("", 4.59), "Alt", "Prt", "Ctrl"],
    ]
    bodies = []
    art = []
    nkeys = 0

    def key(word, x, y, w, h):
        nonlocal nkeys
        nkeys += 1
        bodies.append(orient(_key(w, h, a), (x, y, bottom)))
        if word == "touch":
            for j, (r, m) in enumerate([(6.017, "tungsten"), (5.622, "bezel_black")]):
                b.part(
                    "Touch ID " + str(j),
                    m,
                    turn([(-0.088, r), (-0.026, r), (0.008, r - 0.04)], 48),
                    (x, y, legend + j * 0.037),
                    UP,
                    "keyboard",
                )
        elif word:
            height = 3.24 if len(word) == 1 else 1.76 if len(word) > 2 else 2.162
            off = -h * 0.28 if len(word) > 2 and h > 13 else 0.0
            art.append(label(word, [x, y + off, legend + 0.019], height))

    for j, row in enumerate(rows):
        y = y0 - j * rowstep + (0 if a or j == 0 else 2.85)
        h = (rowstep - 2.39) if a or j > 0 else 11.88
        x0 = left
        for value in row:
            word, width = value if isinstance(value, tuple) else (value, 1.0)
            key(word, x0 + width * px * 0.5, y, width * px - 2.18, h)
            x0 += width * px
        if j == 5:
            for word, x, yoff in [
                ("←", 0.5, -0.25),
                ("↑", 1.5, 0.25),
                ("↓", 1.5, -0.25),
                ("→", 2.5, -0.25),
            ]:
                key(word, x0 + x * px, y + yoff * h, px - 2.18, h * 0.5 - 0.68)
            if not a:
                for w, x in [("PgUp", 0.5), ("PgDn", 2.5)]:
                    key(w, x0 + x * px, y + 0.25 * h, px - 2.18, h * 0.5 - 0.68)
            x0 += px * 3
        if abs((x0 - left) - unit * px) > 0.001:
            raise ValueError((j, (x0 - left) / px))
    if pad:
        nleft = left + 15.0 * px + 0.42
        for j, row in enumerate(
            [
                ["Calc", "Lock", "=", "Back"],
                ["Num", "/", "*", "-"],
                ["7", "8", "9", "+"],
                ["4", "5", "6"],
                ["1", "2", "3", "Ent"],
                ["0", "."],
            ]
        ):
            x = nleft
            for text in row:
                w = 2 if text == "0" else 1
                h = 2 if text in ("+", "Ent") else 1
                key(
                    text,
                    x + 9.19 * w,
                    y0 - j * rowstep + (2.85 if j else 0.0) - (h - 1) * rowstep / 2,
                    w * 18.38 - 2.24,
                    (rowstep * h - 2.39 if j else 11.88),
                )
                x += 18.38 * w
    if not a:
        x = left + 6.56 * px
        y = y0 - 3.5 * rowstep + 2.25
        b.part(
            "TrackPoint",
            "tp_red",
            turn(
                [
                    (-1.17, 3.723),
                    (0.707, 4.16),
                    (1.442, 4.21),
                    (1.87, 3.984),
                    (1.994, 3.654),
                    (1.931, 2.0),
                ],
                64,
            ),
            (x, y, b.z),
            UP,
            "keyboard",
        )
        studs = []
        for i in range(-5, 6):
            for j in range(-5, 6):
                u, v = (i + (j % 2) * 0.5) * 0.676, j * 0.641
                if u * u + v * v < 10.8:
                    studs.append(
                        orient(turn([(1.883, 0.208), (2.121, 0.159)], 8), (x + u, y + v, b.z), UP)
                    )
        b.part("TrackPoint texture", "tp_red", joined(studs), z="keyboard")
    b.part("key field", "keyboard", joined(bodies), z="keyboard")
    b.part("key legends", "laser", joined(art), z="keyboard")
    b.k.dims.update(keys=nkeys)


def _grille(width, height, sx, sy):
    """Dark individual perforation seats in a staggered pattern."""
    data = []
    R = turn([(-0.003, 0.208), (0.004, 0.208)], 7)
    for j, y in enumerate(np.arange(-height / 2, height / 2, sy)):
        for x in np.arange(-width / 2, width / 2, sx):
            data.append(orient(R, [x + (j % 2) * sx / 2, y, 0.0], UP))
    return joined(data)


def _macbase(b):
    w, d, z, f = b.w, b.d, b.z, b.feet
    half = d / 2
    # A continuous radiused belly with the four real contact feet.
    belly = [
        (f, 0.42, 5.26),
        (f + 0.051, 0.73, 4.54),
        (f + 0.153, 1.01, 4.05),
        (f + 0.372, 1.22, 3.53),
        (f + 0.722, 1.71, 3.0),
        (f + 1.092, 1.93, 2.68),
        (f + 1.312, 2.11, 2.49),
        (f + 1.444, 2.16, 2.37),
    ]
    b.part(
        "service cover",
        "apple_alloy",
        orient(
            loft([xyz(h, rounded(w - 2 * u, d - 2 * u, 10.6 - u * 0.69, 15)) for h, _, u in belly]),
            R=UP,
        ),
    )
    b.part(
        "seam",
        "dark_metal",
        slab((w - 4.735, d - 4.735, 0.114), 8.996, 0.024, 16),
        (0, 0, f + 1.487),
    )
    bottom = f + 1.52
    side = 5.18
    q = [
        (bottom, 2.43),
        (bottom + 0.081, 1.89),
        (bottom + 0.34, 1.37),
        (bottom + 0.69, 0.835),
        (bottom + 1.0, 0.445),
        (bottom + 1.46, 0.154),
        (side - 0.336, 0.043),
        (side, 0.0),
    ]
    b.part(
        "case radius",
        "apple_alloy",
        orient(
            loft([xyz(h, rounded(w - 2 * u, d - 2 * u, 10.69 - u * 0.71, 16)) for h, u in q]), R=UP
        ),
    )
    for ix in [-1, 1]:
        for iy in [-1, 1]:
            x, y = ix * (w / 2 - 26.5), iy * (d / 2 - 26.5)
            b.part(
                f"foot {ix} {iy}",
                "black_tpe",
                turn(
                    [
                        (0, 8.89),
                        (0.066, 9.4),
                        (0.31, 9.911),
                        (0.93, 10.52),
                        (1.31, 10.6),
                        (f + 0.105, 10.6),
                    ],
                    64,
                ),
                (x, y, 0),
                UP,
            )
            b.k.cylinder(
                "computer", f"foot {ix} {iy}", b.p + [x, y, f / 2], 10.14, f, UP, "shell", 0.78
            )
            b.part(
                f"foot lip {ix} {iy}",
                "tungsten",
                turn(
                    [
                        (f - 0.054, 10.808),
                        (f + 0.018, 10.808),
                        (f + 0.018, 10.583),
                        (f - 0.054, 10.583),
                    ],
                    64,
                    True,
                ),
                (x, y, 0),
                UP,
            )
            b.part(
                f"screw {ix} {iy}",
                "tungsten",
                turn([(f - 0.025, 1.298), (f + 0.027, 1.298)], 48),
                (ix * (w / 2 - 10.61), iy * (d / 2 - 10.21), 0),
                UP,
            )
    top = z - 1.189
    length = d - 24.12
    thick = 8.23
    # Pockets on both sides extend into the chassis past the end of each
    # socket. The opposite edge carries HDMI, SD and a third USB-C.
    outline = Polygon(rounded(w, d, 10.69, 16))
    for sign in [-1, 1]:
        outline = outline.difference(
            Polygon(rounded(thick + 0.67, length, 0.0) + [sign * (w / 2 - thick / 2 + 0.335), 0])
        )
    b.part(
        "middle housing",
        "apple_alloy",
        extrusion(np.asarray(outline.exterior.coords)[:-1], top - side),
        (0, 0, (side + top) / 2),
    )
    left = []
    for name, y in [("mag", 81.23), ("usb", 62.73), ("usb", 47.86)]:
        active = abs(y - b.offset) < 0.001
        w0, h0, r0 = socket_apple(b.k, name, y - b.offset, active)
        left.append(rounded(w0, h0, r0, 22) + [y, b.port - (side + top) / 2])
    left.append(ellipse(3.72, n=80) + [34.98, b.port - (side + top) / 2])
    cut = rounded(length, top - side, 0)
    b.part(
        "left port plate",
        "apple_alloy",
        extrusion(cut, 0.51, left),
        (-w / 2 + 0.255, 0, (side + top) / 2),
        UP.T,
        "ports",
    )
    b.part(
        "headphone sleeve",
        "usb_steel",
        turn([(0.0, 1.86), (7.5, 1.86), (7.5, 1.73), (0.134, 1.73), (0.0, 1.813)], 72, True),
        (-w / 2, 34.98, b.port),
        z="ports",
    )
    b.part(
        "jack floor",
        "keyboard_tray",
        turn([(7.35, 1.81), (7.71, 1.81)], 48),
        (-w / 2, 34.98, b.port),
        z="ports",
    )
    right = []
    D = np.array(
        [
            [7.18, 0.458],
            [6.89, 2.07],
            [-6.89, 2.07],
            [-7.18, 0.458],
            [-7.18, -1.09],
            [-5.74, -2.11],
            [5.74, -2.11],
            [7.18, -1.09],
        ]
    )
    for i, (contour, y) in enumerate(
        [
            (D, 81.23),
            (rounded(9.18, 3.32, 1.66, 18), 62.73),
            (rounded(26.65, 2.63, 0.93, 12), 38.16),
        ]
    ):
        right.append(contour + [y, b.port - (side + top) / 2])
        b.part(
            f"right shadow {i}",
            "keyboard_tray",
            extrusion(contour, 3.8),
            (w / 2 - 3.0, y, b.port),
            UP.T,
            "ports",
        )
        b.part(
            f"right tongue {i}",
            "usb_tongue",
            slab((0.79, [11.02, 6.431, 21.89][i], 0.56), 0.19, 0.092),
            (w / 2 - 0.846, y, b.port),
            z="ports",
        )
    b.part(
        "right port plate",
        "apple_alloy",
        extrusion(cut, 0.52, right),
        (w / 2 - 0.26, 0, (side + top) / 2),
        UP.T,
        "ports",
    )
    for sign in [-1, 1]:
        for y, ln in [(-50.85, 51.53), (2.68, 49.29)]:
            data = bezel([capsule(-0.15, ln, 0.739), capsule(0.15, ln, 0.739)], 8, False)
            b.part(
                f"air slot {sign} {y}",
                "keyboard_tray",
                data,
                (sign * (w / 2 - 0.367), y, 4.145),
                z="ports",
            )
    # Integrated keyboard well, trackpad opening and front finger cut.
    aperture = rounded(273.9, 110.14, 4.37, 14) + [0, 34.275]
    pad = rounded(128.32, 79.24, 5.497, 16) + [0, -63.855]
    edge = Polygon(rounded(w, d, 10.69, 16)).difference(
        Polygon(rounded(86.0, 4.84, 2.16, 12) + [0, -half - 0.39])
    )
    b.part(
        "palmrest",
        "apple_alloy",
        extrusion(np.asarray(edge.exterior.coords)[:-1], z - top, [aperture, pad]),
        (0, 0, (z + top) / 2),
    )
    b.small(
        "keyboard bowl",
        "keyboard_tray",
        (0, 34.275, z - 0.744),
        (273.904, 110.145, 0.873),
        4.372,
        0.22,
        z="keyboard",
    )
    b.small(
        "trackpad gap", "speaker", (0, -63.855, z - 0.871), (128.324, 79.247, 0.721), 5.499, 0.239
    )
    b.small("trackpad", "trackpad", (0, -63.855, z - 0.33), (127.792, 78.711, 0.61), 5.19, 0.151)
    grille = _grille(10.62, 107.0, 0.966, 0.93)
    for ix in [-1, 1]:
        b.part(f"speaker {ix}", "speaker", grille, (ix * 145.774, 34.41, z + 0.003), z="keyboard")
    b.frame(8.23, (16.54, 3.31) if b.k.product == "mac-mag" else (9.18, 3.32))
    b.k.dims.update(
        lid_thickness=4.73,
        mag_from_center=81.23,
        usbc_from_center=[62.73, 47.86],
        phones_from_center=34.98,
        foot_diameter=21.20,
        foot_inset=26.50,
    )


def build(k):
    if k.product in MAC:
        b = Notebook(
            k, 310.84, 216.30, 11.83, 1.61, 8.013, 81.23 if k.product == "mac-mag" else 62.73
        )
        _macbase(b)
    else:
        from .think_connectors import base

        b = base(k, Notebook)
    keys(b)
    b.lid()
