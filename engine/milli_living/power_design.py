"""Notebook mating parts, mm. See the product source and uncertainty ledger.

The receptacle mouth is x=0. The free end of a plug is x=0 in its own
frame. A positive translation of the latter inserts the plug. The MagSafe
field is applied at runtime by magsafe.MagSafe3, outside the static drawing.
"""

import numpy as np

from .modelkit import (
    UP,
    I,
    Kit,
    bezel,
    joined,
    loft,
    logtube,
    orient,
    rounded,
    slab,
    turn,
    xyz,
)

MAC = ("mac-mag", "mac-usb")
NAMES = (*MAC, "p52", "x230")


def capsule(x, w, h):
    return x, w, h, h * 0.5


def walls(kit, body, label, outer, inner, zone, *, origin=(0, 0, 0), n=7):
    """Decompose a sleeve only in azimuth. Its axis stays open."""
    if np.shape(origin) != (3,):
        raise ValueError("sleeve origin must have three coordinates")
    rings = []
    for x, w, h, r in [*outer, *inner]:
        rings.append(xyz(x, rounded(w, h, r, n)) + origin)
    kit.walls(body, label, rings, zone)


def socket_apple(k, kind, y, active):
    p = np.array([0.0, y, 0.0])
    z = "inlet" if active else "adjacent"
    prefix = kind + f"{y:+g}"

    def add(label, mat, data, o=(0, 0, 0), R=I):
        k.part("computer", prefix + "/" + label, mat, data, p + o, R, z)

    if kind == "mag":
        outside = [
            capsule(0, 16.54, 3.31),
            capsule(0.08, 16.54, 3.31),
            capsule(1.66, 16.54, 3.31),
        ]
        inside = [
            capsule(1.66, 16.24, 3.01),
            capsule(0.16, 16.24, 3.01),
            capsule(0.048, 16.398, 3.168),
            capsule(0.0, 16.52, 3.29),
        ]
        add("entry bevel", "apple_cut", bezel(outside + inside, 24))
        add(
            "recess",
            "usb_steel",
            bezel(
                [
                    capsule(1.375, 16.244, 3.014),
                    capsule(1.67, 16.244, 3.014),
                    capsule(1.67, 10.5, 1.261),
                    capsule(1.417, 10.5, 1.261),
                    capsule(1.375, 10.58, 1.341),
                ],
                24,
            ),
        )
        add(
            "island",
            "usb_tongue",
            bezel(
                [
                    capsule(1.263, 10.38, 1.14),
                    capsule(1.292, 10.468, 1.228),
                    capsule(1.7, 10.468, 1.228),
                ],
                24,
                False,
            ),
        )
        add(
            "floor",
            "dark_metal",
            bezel([capsule(1.678, 16.55, 3.32), capsule(1.91, 16.55, 3.32)], 16, False),
        )
        for j in range(5):
            dy = (j - 2) * 1.9
            add(
                f"counterbore {j}",
                "tungsten",
                turn([(1.25, 0.407), (1.3, 0.407), (1.3, 0.353), (1.25, 0.353)], 48, True),
                (0, dy, 0),
            )
            add(
                f"pad {j}",
                "usb_gold",
                turn([(1.226, 0.289), (1.23, 0.321), (1.248, 0.348), (1.307, 0.348)], 56),
                (0, dy, 0),
            )
            if active:
                k.cylinder("computer", f"mag-pad-{j}", p + [1.27, dy, 0], 0.348, 0.088, zone=z)
        if active:
            walls(
                k,
                "computer",
                "mag-wall",
                [outside[0], outside[-1]],
                [inside[0], inside[1]],
                z,
                origin=p,
                n=11,
            )
            k.box("computer", "mag-base", p + [1.54, 0, 0], (0.33, 16.4, 3.12), zone=z)
            k.box("computer", "mag-carrier", p + [1.328, 0, 0], (0.13, 10.35, 1.15), zone=z)
        return 16.54, 3.31, 1.655
    # Rounded outer cut and stainless channel. Receptacle datum follows the
    # section measured on the TYPE-C-31 comparator, not a proprietary BOM.
    add(
        "chamfer",
        "apple_cut",
        bezel(
            [
                capsule(0, 9.18, 3.32),
                capsule(0.59, 9.18, 3.32),
                capsule(0.59, 8.957, 3.097),
                capsule(0.114, 8.957, 3.097),
                capsule(0.037, 9.037, 3.177),
                capsule(0, 9.142, 3.282),
            ],
            20,
        ),
    )
    outer = [(0.19, 8.94, 3.16, 1.25), (6.99, 8.94, 3.16, 1.25)]
    inner = [
        (6.99, 8.34, 2.56, 0.95),
        (0.39, 8.34, 2.56, 0.95),
        (0.24, 8.58, 2.80, 1.07),
        (0.19, 8.744, 2.964, 1.152),
    ]
    add("shell", "usb_steel", bezel(outer + inner, 20))
    add(
        "insulator",
        "usb_tongue",
        bezel(
            [(1.02, 6.14, 0.4, 0.091), (1.12, 6.39, 0.6, 0.191), (6.37, 6.39, 0.6, 0.191)],
            16,
            False,
        ),
    )
    add(
        "heel",
        "usb_tongue",
        bezel(
            [(5.66, 6.39, 0.65, 0.205), (5.87, 6.59, 1.2, 0.38), (7.15, 6.59, 1.2, 0.38)],
            10,
            False,
        ),
    )
    add(
        "tail",
        "bezel_black",
        bezel([capsule(6.9, 8.96, 3.18), capsule(7.32, 8.96, 3.18)], 14, False),
    )
    strips = []
    for s in (-1, 1):
        for j in range(12):
            length = 3.93 if j in (0, 3, 8, 11) else 3.56
            strips.append(
                orient(
                    slab((length, 0.213, 0.061), 0.067, 0.016, 4),
                    (5.55 - length * 0.5, (j - 5.5) * 0.5, s * 0.32),
                )
            )
        for side in (-1, 1):
            add(
                f"spring {side} {s}",
                "usb_steel",
                slab((1.925, 0.71, 0.049), 0.09, 0.017, 5),
                (3.23, side * 1.984, s * 1.276),
            )
    add("contact array", "usb_gold", joined(strips))
    if active:
        walls(
            k,
            "computer",
            "typeC-entry",
            [outer[0], (0.39, *outer[0][1:])],
            [inner[1], inner[-1]],
            z,
            origin=p,
            n=9,
        )
        walls(
            k,
            "computer",
            "typeC-channel",
            [(0.39, *outer[0][1:]), outer[1]],
            inner[:2],
            z,
            origin=p,
            n=9,
        )
        k.box("computer", "typeC-board", p + [3.44, 0, 0], (4.84, 6.39, 0.7), zone=z)
        k.box("computer", "typeC-heel", p + [6.35, 0, 0], (0.98, 6.59, 1.2), zone=z)
        k.box("computer", "typeC-stop", p + [7.1, 0, 0], (0.4, 9.0, 3.1), zone=z)
    return 9.18, 3.32, 1.66


def magsafe(k):
    def add(label, mat, data, p=(0, 0, 0), R=I, z="tip"):
        k.part("plug", label, mat, data, p, R, z)

    add(
        "slip edge",
        "usb_steel",
        bezel(
            [
                capsule(-1.31, 15.48, 2.46),
                capsule(-1.22, 15.82, 2.8),
                capsule(-0.44, 15.82, 2.8),
                capsule(-0.38, 15.794, 2.774),
                capsule(-0.275, 15.57, 2.55),
                capsule(-0.261, 15.49, 2.47),
                capsule(-0.261, 10.45, 1.31),
                capsule(-0.317, 10.34, 1.2),
                capsule(-1.31, 10.34, 1.2),
            ],
            28,
        ),
    )
    add(
        "pogo socket",
        "usb_tongue",
        bezel(
            [
                capsule(-1.32, 10.352, 1.212),
                capsule(-0.28, 10.352, 1.212),
                capsule(-0.246, 10.284, 1.144),
            ],
            24,
            False,
        ),
    )
    for j in range(5):
        dy = (j - 2) * 1.9
        o = (0, dy, 0)
        add(
            f"guide {j}",
            "tungsten",
            turn(
                [
                    (-0.38, 0.437),
                    (-0.263, 0.437),
                    (-0.206, 0.385),
                    (-0.206, 0.304),
                    (-0.38, 0.304),
                ],
                64,
                True,
            ),
            o,
        )
        add(
            f"pogo {j}",
            "usb_gold",
            turn(
                [
                    (-0.357, 0.303),
                    (-0.146, 0.303),
                    (-0.082, 0.279),
                    (-0.037, 0.223),
                    (-0.006, 0.156),
                    (0, 0.11),
                ],
                64,
            ),
            o,
        )
        k.cylinder("plug", f"pogo-{j}", (-0.142, dy, 0), 0.287, 0.284, zone="tip")
    k.convex(
        "plug",
        "magnet",
        np.vstack(
            [
                xyz(x, rounded(w, h, h / 2, 13))
                for x, w, h in (
                    (-1.28, 15.62, 2.6),
                    (-1.2, 15.82, 2.8),
                    (-0.43, 15.82, 2.8),
                    (-0.26, 15.49, 2.47),
                )
            ]
        ),
        "tip",
    )
    add(
        "insulating seam",
        "white_tpe",
        bezel([capsule(-1.47, 17.2, 3.5), capsule(-1.25, 17.2, 3.5)], 18, False),
        z="grip",
    )
    add(
        "anodized body",
        "apple_alloy",
        bezel(
            [
                capsule(-21.87, 17.96, 4.49),
                capsule(-21.78, 18.54, 5.07),
                capsule(-21.51, 18.88, 5.41),
                capsule(-21.19, 18.94, 5.47),
                capsule(-1.68, 18.94, 5.47),
                capsule(-1.47, 18.86, 5.39),
                capsule(-1.36, 18.63, 5.16),
                capsule(-1.33, 18.37, 4.9),
            ],
            20,
            False,
        ),
        z="grip",
    )
    for s in [-1, 1]:
        add(
            f"LED rim {s}",
            "tungsten",
            turn([(-0.022, 0.798), (0.025, 0.798), (0.025, 0.671), (-0.022, 0.671)], 60, True),
            (-8.7, 0, s * 2.695),
            UP,
            "grip",
        )
        add(
            f"diffuser {s}",
            "status_off",
            turn([(-0.04, 0.677), (0.04, 0.677)], 60),
            (-8.7, 0, s * 2.695),
            UP,
            "grip",
        )
    add(
        "cable exit",
        "white_tpe",
        turn([(-32.1, 1.79), (-31.94, 1.951), (-22.28, 2.1), (-21.91, 2.32), (-21.77, 2.32)], 64),
        z="grip",
    )
    k.convex(
        "plug",
        "mag-housing",
        np.vstack([xyz(x, rounded(18.94, 5.47, 2.735, 10)) for x in [-21.7, -1.33]]),
        "grip",
        0.56,
    )
    k.cylinder("plug", "relief", (-26.94, 0, 0), 1.985, 10.3, zone="grip", mu=0.62)
    k.dims.update(
        pin_pitch=1.90,
        pin_count=5,
        cavity=[16.24, 3.01],
        plug=[15.82, 2.80],
        pin_contact=1.226,
        usable_depth=1.22,
        rest_height=2.735,
        cable_exit=-32.0,
        cord_radius=1.611,
    )


def usb_plug(k):
    def add(label, mat, data, p=(0, 0, 0), R=I, z="tip"):
        k.part("plug", label, mat, data, p, R, z)

    outer = [
        capsule(-6.7, 8.25, 2.4),
        capsule(-0.25, 8.25, 2.4),
        capsule(-0.074, 8.174, 2.324),
        capsule(-0.023, 8.125, 2.275),
        capsule(0, 8.05, 2.2),
    ]
    inner = [
        capsule(0, 7.923, 2.073),
        capsule(-0.035, 7.808, 1.958),
        capsule(-0.093, 7.75, 1.9),
        capsule(-6.70, 7.75, 1.9),
    ]
    add("plug shell", "usb_steel", bezel(outer + inner, 28))
    # White plug insert narrows toward the contact bed. The relief remains hollow.
    add(
        "insulator",
        "white_abs",
        bezel(
            [
                capsule(-6.67, 7.755, 1.905),
                capsule(-0.32, 7.755, 1.905),
                capsule(-0.32, 7.314, 1.464),
                capsule(-0.912, 7.188, 1.338),
                capsule(-1.16, 6.926, 1.076),
                capsule(-5.83, 6.926, 1.076),
                capsule(-6.09, 7.29, 1.44),
                capsule(-6.67, 7.29, 1.44),
            ],
            20,
        ),
    )
    add(
        "plug heel",
        "usb_tongue",
        bezel([capsule(-6.91, 7.83, 1.98), capsule(-6.33, 7.83, 1.98)], 12, False),
    )
    pads = []
    for side in [-1, 1]:
        for j in range(12):
            y = (j - 5.5) * 0.5
            x0 = -1.041 if j in [0, 3, 8, 11] else -1.166
            data = loft(
                [
                    xyz(x, rounded(0.214, 0.089, 0.036, 4) + [y, side * z])
                    for x, z in (
                        (-5.53, 0.571),
                        (-2.67, 0.527),
                        (-1.74, 0.434),
                        (-1.42, 0.429),
                        (-1.29, 0.437),
                        (x0, 0.585),
                    )
                ]
            )
            pads.append(data)
        add(
            f"spring {side}",
            "tungsten",
            slab((3.87, 0.129, 0.48), 0.058, 0.023, 6),
            (-3.584, 3.366 * side, 0),
        )
    add("gold springs", "usb_gold", joined(pads))
    walls(k, "plug", "typeC-lip", outer[1::3], inner[0:3:2], "tip", n=9)
    walls(k, "plug", "typeC-shell", outer[:2], inner[-2:], "tip", n=9)
    # Analytic contact faces flank an open slot and stop short of the board.
    for s in [-1, 1]:
        k.box("plug", f"tongue-slot{s}", (-3.605, 0, s * 0.687), (5.13, 6.50, 0.60), zone="tip")
        k.box("plug", f"tongue-end{s}", (-3.605, s * 3.42, 0), (5.13, 0.273, 0.91), zone="tip")
    k.box("plug", "stop", (-6.53, 0, 0), (0.4, 7.55, 1.79), zone="tip")
    body = [
        (-24.17, 10.53, 4.9, 2.11),
        (-24.11, 10.891, 5.261, 2.29),
        (-23.85, 11.137, 5.507, 2.4135),
        (-23.63, 11.16, 5.53, 2.425),
        (-7.19, 11.16, 5.53, 2.425),
        (-6.98, 11.08, 5.45, 2.385),
        (-6.85, 10.855, 5.225, 2.272),
        (-6.82, 10.67, 5.04, 2.18),
    ]
    add("USB-C grip", "white_abs", bezel(body, 18, False), z="grip")
    add(
        "plug seam",
        "white_tpe",
        bezel([capsule(-6.859, 10.63, 4.97), capsule(-6.65, 10.46, 4.8)], 16, False),
        z="grip",
    )
    add(
        "strain relief",
        "white_tpe",
        turn(
            [
                (-34.0, 1.737),
                (-33.865, 1.921),
                (-24.64, 2.136),
                (-24.38, 2.218),
                (-24.21, 2.36),
                (-24.139, 2.379),
            ],
            64,
        ),
        z="grip",
    )
    k.convex(
        "plug",
        "typeC-grip",
        np.vstack([xyz(x, rounded(w, h, r, 8)) for x, w, h, r in body[::2]]),
        "grip",
        0.48,
    )
    k.cylinder("plug", "relief", (-29.07, 0, 0), 2.05, 9.86, zone="grip", mu=0.59)
    k.dims.update(
        cavity=[8.34, 2.56],
        plug=[8.25, 2.4],
        wall=0.25,
        inner=[7.75, 1.9],
        projection=6.65,
        usable_depth=6.50,
        rest_height=2.765,
        cable_exit=-33.99,
        cord_radius=1.599,
    )


def cable_path(k):
    """Unconstrained resting curve used to initialize a loose lead."""
    radius = k.dims["cord_radius"]
    x0 = k.dims["cable_exit"]
    rise = k.dims["rest_height"] - radius
    distance = np.linspace(0, 328, 171)
    u = np.minimum(distance / (52.0 + rise * 3.0), 1.0)
    # Rolling the cord gently away from the computer leaves the port exposed.
    return np.column_stack(
        [
            x0 - 92 * np.sin(distance / 134) - 21 * np.sin(distance / 103) - 0.27 * distance,
            -107 * (1 - np.cos(distance / 106)) + 0.14 * distance * np.sin(distance / 100),
            -rise * u * u * (3.0 - 2.0 * u),
        ]
    )


def cable(k):
    radius = k.dims["cord_radius"]
    points = cable_path(k)
    mat = "woven" if k.product in MAC else "black_tpe"
    if mat == "woven":
        # Two opposing thread paths subtly displace the actual braid silhouette.
        data = logtube(points, radius, n=32)
        k.part("lead", "jacket", mat, data, zone="lead")
        sample = np.linspace(0, 1, 330)
        sample = sample * 25
        axis = np.column_stack([np.interp(sample, np.arange(len(points)), col) for col in points.T])
        t = np.gradient(axis, axis=0)
        t /= np.linalg.norm(t, axis=1)[:, None]
        h = np.cross(t, [0.0, 0.0, 1.0])
        h /= np.linalg.norm(h, axis=1)[:, None]
        v = np.cross(t, h)
        d = np.cumsum(np.linalg.norm(np.gradient(axis, axis=0), axis=1))
        braid = []
        for s in [-1, 1]:
            for j in range(12):
                a = (s * d * 0.519 + j * np.pi / 6)[:, None]
                rad = radius - 0.099 + s * 0.037 * np.sin(d * 12.46)[:, None]
                braid.append(logtube(axis + rad * (np.cos(a) * h + np.sin(a) * v), 0.121, 6))
        k.part("lead", "braid", mat, joined(braid), zone="lead")
    else:
        k.part("lead", "cord", mat, logtube(points, radius, 28), zone="lead")


def make(name, *, with_cable=False):
    if name not in NAMES:
        raise KeyError(name)
    from .notebooks import build

    k = Kit(name)
    build(k)
    if name == "mac-mag":
        magsafe(k)
    elif name == "mac-usb":
        usb_plug(k)
    else:
        from .think_connectors import plug

        plug(k)
    if with_cable:
        cable(k)
    return k
