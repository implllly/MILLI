"""Two cabinet key studies in mm, using independent, synthetic edge patterns.

The 2100 lock has a small rectangular bow. The C-334 has a broad stamped
shoulder and a second row of edge reliefs. Envelope dimensions come from the
catalogue drawings. Neither key encodes a customer cylinder.
"""

import numpy as np
from shapely.geometry import Polygon

from .modelkit import (
    UP,
    I,
    Kit,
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


def _stamped(outer, holes, thick):
    inner = Polygon(outer, holes)
    p = inner.buffer(-0.52, join_style=1).buffer(0.52, quad_segs=6, join_style=1)
    return extrusion(
        np.asarray(p.exterior.coords[:-1]), thick, [np.array(x.coords[:-1]) for x in p.interiors]
    )


def _rim(shape, offset, thick, height):
    p = Polygon(shape).buffer(offset, quad_segs=5)
    start = np.array(p.exterior.coords[:-1])
    inner = np.array(p.buffer(-thick, quad_segs=4).exterior.coords[:-1])
    return extrusion(start, height, [inner])


def _emboss(value, origin, scale=1.0):
    pts = np.array([[0, 0], [1, 0], [1, 1], [1, 2], [0, 2], [0, 1]])
    segments = [(0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 0), (5, 2)]
    letters = {"0": "012345", "1": "12", "2": "01346", "3": "01236", "4": "1256"}
    items = []
    for i, letter in enumerate(value):
        for seg in letters[letter]:
            a, b = pts[list(segments[int(seg)])]
            m = (a + b) * 0.5
            data = slab([1.15 * scale, 0.16 * scale, 0.13], 0.06 * scale, 0.028, 3)
            x = (i - (len(value) - 1) / 2) * 1.5 + m[0] - 0.5
            p = np.array(origin) + np.r_[(1.0 - m[1]) * scale, -x * scale, 0.0]
            items.append(orient(data, p, rot("z", 90 if a[0] != b[0] else 0)))
    return joined(items)


def _grip(kit, large):
    L, W, T = (46.5, 25.0, 2.18) if large else (38.0, 20.0, 1.98)
    if large:
        # Outline in the face plane. The long triangular key-ring slot has
        # rolled edges. Both stamped faces receive an actual recessed field.
        contour = np.array(
            [
                [-L, -0.45],
                [-L, 0.45],
                [-43.13, 11.51],
                [-42.48, W / 2],
                [-30.61, 12.5],
                [-29.43, 11.57],
                [-27.35, 7.86],
                [-25.12, 5.71],
                [-22.14, 5.71],
                [-22.14, -5.71],
                [-25.12, -5.71],
                [-27.35, -7.86],
                [-29.43, -11.57],
                [-30.61, -W / 2],
                [-42.48, -W / 2],
                [-43.13, -11.51],
            ]
        )
        slot = np.array(
            Polygon([(-44.38, 0), (-40.64, 8.86), (-40.64, -8.86)])
            .buffer(0.5, quad_segs=8)
            .exterior.coords[:-1]
        )
        field = rounded(8.50, 18.01, 1.18) + [-34.48, 0]
        emboss = "334"
        letter = -34.65
        neck = -22.14
        panels = [[-40.09, -29.65, 0, 24.82], [-45.02, -43.8, 0, 5.43], [-29.65, -22.14, 0, 11.46]]
        for side in [-1, 1]:
            kit.box(
                "key",
                "rail" + str(side),
                [-41.8, side * 9.37, 0],
                [6.8, 2.69, T],
                rot("z", side * -23),
                "grip",
            )
    else:
        contour = rounded(14.0, W, 1.45) + [-31.0, 0]
        slot = rounded(3.67, 5.48, 0.72) + [-34.86, 0]
        field = rounded(6.61, 16.87, 0.88) + [-28.56, 0]
        emboss = "2100"
        letter = -28.62
        neck = -20.04
        panels = [
            [-32.94, -24.0, 0, 19.9],
            [-38.0, -36.85, 0, 17.45],
            [-36.85, -32.94, 6.43, 6.94],
            [-36.85, -32.94, -6.43, 6.94],
            [-24.0, neck, 0, 11.5],
        ]
        kit.part(
            "key",
            "stepped shoulder",
            "key_steel",
            slab((4.09, 11.52, T), 0.6, 0.12),
            [-22.06, 0, 0],
            zone="shoulder",
        )
    for i, (a, b, mid, depth) in enumerate(panels):
        zone = "shoulder" if not large and i == len(panels) - 1 else "grip"
        kit.box(
            "key",
            "handle" + str(i),
            [(a + b) * 0.5, mid, 0],
            [b - a, depth, T + (0.265 if zone == "grip" else 0.0)],
            zone=zone,
            mu=0.64,
        )
    kit.part("key", "pierced bow", "key_steel", _stamped(contour, [slot], T), zone="grip")
    for sign in [-1, 1]:
        k = "front" if sign > 0 else "back"
        kit.part(
            "key",
            "edge " + k,
            "rim_steel",
            _rim(contour, -0.30, 0.46, 0.158),
            [0, 0, sign * (T / 2 + 0.067)],
            zone="grip",
        )
        kit.part(
            "key",
            "slot " + k,
            "rim_steel",
            _rim(slot, 0.60, 0.42, 0.12),
            [0, 0, sign * (T / 2 + 0.052)],
            zone="grip",
        )
        kit.part(
            "key",
            "stamp " + k,
            "rim_steel",
            _rim(field, -0.02, 0.32, 0.15),
            [0, 0, sign * (T / 2 + 0.062)],
            zone="grip",
        )
        if sign == 1:
            kit.part(
                "key",
                "raised size mark",
                "rim_steel",
                _emboss(emboss, [letter, 0, T / 2 + 0.053], 1.53 if large else 1.22),
                zone="grip",
            )
        grooves = []
        for i in range(4):
            for r in [-1, 1]:
                mid = 4.56 + 0.62 * i
                grooves.append(
                    orient(
                        slab((3.9, 0.287, 0.11), 0.13, 0.045, 4),
                        [letter, mid * r, sign * (T / 2 + 0.047)],
                    )
                )
        kit.part("key", "pressing " + k, "key_grain", joined(grooves), zone="grip")
    return neck


def section(y0, y1, large, scale=1.0):
    # Two different longitudinal millings on opposite faces. The centre ribs
    # are constant across the blade; only the outer margins carry edge cuts.
    a = 0.915 if large else 0.832
    fixed = np.array(
        [
            -1.658,
            -1.51,
            -1.386,
            -1.202,
            -1.04,
            -0.934,
            -0.808,
            -0.732,
            -0.57,
            -0.416,
            -0.315,
            -0.223,
            -0.117,
            0.115,
            0.270,
            0.416,
            0.552,
            0.674,
            0.817,
            0.949,
            1.12,
            1.263,
            1.436,
            1.52,
            1.641,
        ]
    )
    y = np.r_[
        y0,
        y0 + 0.114,
        y0 + 0.205,
        (y0 + 0.205 - 1.658) * 0.5,
        fixed,
        (y1 - 0.205 + 1.658) * 0.5,
        y1 - 0.205,
        y1 - 0.114,
        y1,
    ]

    def depth(q):
        return np.interp(
            q,
            [
                -3.8,
                -1.43,
                -1.25,
                -1.15,
                -0.69,
                -0.57,
                -0.345,
                0.09,
                0.19,
                0.37,
                0.75,
                0.87,
                0.98,
                1.2,
                1.38,
                1.56,
                3.8,
            ],
            [
                0,
                0,
                0.124,
                0.231,
                0.231,
                0.168,
                0,
                0,
                0.12,
                0.402,
                0.402,
                0.306,
                0.156,
                0,
                0,
                0.0,
                0,
            ],
        )

    za = a - depth(y)
    zb = -a + depth(-y if large else -y - 0.144) * 0.81
    za[[0, 1, -2, -1]] -= [0.168, 0.049, 0.049, 0.168]
    zb[[0, 1, -2, -1]] += [0.168, 0.049, 0.049, 0.168]
    if np.any(np.diff(y) <= 0):
        raise ValueError((y0, y1))
    return y, zb * scale, za * scale


def edge(x, large, side):
    # The combinations are synthetic, distinct from the two catalogue photos.
    width = 3.54 if large else 3.31
    t = -x
    levels = (
        (
            [0.0, 0.86, 0.08, 1.28, 0.19, 0.88, 0.34]
            if side > 0
            else [0.49, 1.03, 0.21, 0.47, 1.18, 0.03, 0.82]
        )
        if large
        else ([0.0] * 7 if side > 0 else [0.39, 1.19, 0.13, 0.82, 1.23, 0.28, 0.92])
    )
    distance = np.linspace(3.08, 17.7 if large else 15.91, len(levels))
    valley = np.max(
        np.maximum(0.0, (np.array(levels) - np.maximum(0.0, np.abs(t - distance) - 0.245) * 1.22))
    )
    z = width - max(valley, 1.206 * max(0.0, 1.0 - t / 1.64))
    return side * z


def _closed(rows):
    import mapbox_earcut as ear

    vertices, faces = loft(rows)
    size = len(rows[0])
    idx = ear.triangulate_float64(
        np.ascontiguousarray(rows[-1][:, 1:]), np.array([size], dtype=np.uint32)
    ).reshape(-1, 3)
    k = ear.triangulate_float64(
        np.ascontiguousarray(rows[0][:, 1:]), np.array([size], dtype=np.uint32)
    ).reshape(-1, 3)
    return vertices[:-2], np.vstack([faces[: -2 * size], k[:, ::-1], idx + size * (len(rows) - 1)])


def _blade(kit, large, neck):
    root = neck - 0.305
    xs = np.linspace(root, 0, 171)
    rows = []
    station = []
    for x in xs:
        y, lo, hi = section(edge(x, large, -1), edge(x, large, 1), large, min(1.0, 0.56 - 1.41 * x))
        lo = xyz(x, np.column_stack([y, lo]))
        hi = xyz(x, np.column_stack([y, hi]))
        station.append([lo, hi])
        rows.append(np.vstack([lo, hi[::-1]]))
    kit.part("key", "milled blade", "key_steel", _closed(rows), zone="teeth", smooth=28)
    q = np.asarray(station)
    # The transverse guide profile runs the whole working length. Keep it
    # separate from the varying left and right edges, including the bevel.
    for j in range(4, q.shape[2] - 5):
        kit.convex("key", f"milling/{j}", q[[0, -4], :, j : j + 2].reshape(-1, 3), "flank", 0.28)
        kit.convex("key", f"tip/{j}", q[[-4, -1], :, j : j + 2].reshape(-1, 3), "flank", 0.28)
    for side in [-1, 1]:
        for i in range(0, len(xs) - 1, 3):
            b = np.array([i, min(len(xs) - 1, i + 3)])
            margin = q[b, :, :5] if side < 0 else q[b, :, -5:]
            kit.convex("key", f"cut/{side}/{i}", margin.reshape(-1, 3), "teeth", 0.32)


def _keyway(kit, large, neck):
    limit = 3.54 if large else 3.31
    y, lo, hi = section(-limit, limit, large)
    blade = Polygon(np.vstack([np.stack([y, lo], axis=1), np.stack([y, hi], axis=1)[::-1]]))
    # Manufacturing clearances are provisional. Retain the channels in the
    # physics shell using inward-facing strips. The front lead is wider.
    depth = -neck + 0.29
    keyway = blade.buffer(0.152, join_style=2)
    opening = np.array(keyway.exterior.coords[:-1])
    diameter = 13.3 if large else 12.20
    rim = ellipse(diameter, n=128)
    kit.part(
        "rotor",
        "cylinder plug",
        "lock_metal",
        extrusion(rim, depth - 0.41, [opening]),
        [(depth + 0.41) / 2, 0, 0],
        UP.T,
        "keyway",
    )
    flare = np.array(Polygon(opening).buffer(0.212, join_style=2).exterior.coords[:-1])
    kit.part(
        "rotor",
        "bevelled entry face",
        "rim_steel",
        extrusion(ellipse(diameter - 0.14, n=128), 0.41, [flare]),
        [0.205, 0, 0],
        UP.T,
        "keyway",
    )
    # Offset vertices using each adjacent edge's normal to preserve a bijective
    # indexing even when a buffer implementation drops collinear points.
    q = np.roll(opening, -1, axis=0) - opening
    q /= np.linalg.norm(q, axis=1)[:, None]
    n = np.stack([-q[:, 1], q[:, 0]], axis=1)
    n = n + np.roll(n, 1, axis=0)
    n /= np.linalg.norm(n, axis=1)[:, None]
    mouth = opening + 0.22 * n
    kit.part(
        "rotor",
        "entry ramp",
        "nickel",
        loft(
            [
                xyz(0.0, mouth),
                xyz(0.411, opening),
                xyz(0.411, opening + 0.032 * n),
                xyz(0.0, mouth + 0.032 * n),
            ],
            True,
        ),
        zone="keyway",
    )
    # Dark interior backing stays behind the key even at full insertion.
    kit.part(
        "rotor",
        "bottom of plug",
        "dark_metal",
        turn([(depth, diameter / 2), (depth + 0.5, diameter / 2)], 96),
        zone="keyway",
    )
    kit.cylinder("rotor", "stop", [depth + 0.25, 0, 0], diameter * 0.5, 0.5, I, "keyway")
    # Derive the inner collision surface from the same normal offset as
    # the bore. A vertical offset narrows the channel on steep flanks.
    for sign in [1, -1]:
        chain = opening[opening[:, 1] * sign > 0]
        chain = chain[np.argsort(chain[:, 0])]
        stations, z = chain.T
        if np.any(np.diff(stations) <= 0):
            raise ValueError("Non-monotone keyway wall")
        for i in range(len(stations) - 1):
            pts = []
            a = i
            b = i + 1
            for x in [0.0, 0.42, depth]:
                for j in (a, b):
                    for v in [z[j] + sign * (0.206 if x == 0 else 0), sign * 4.72]:
                        pts.append((x, stations[j], v))
            kit.convex("rotor", f"ward/{sign}/{i}", np.array(pts), "keyway", 0.27)
        kit.box(
            "rotor",
            "lateral" + str(sign),
            [depth * 0.5, (limit + 0.152 + 1.0) * sign, 0],
            [depth, 2, 6.2],
            zone="keyway",
        )
    # A revolving inner plug, a separate fixed collar and the actual case.
    size = 19.0 if large else 18.0
    lip = 11.0 if large else 12.1
    fixed = "lock"
    kit.part(
        fixed,
        "scutcheon",
        "nickel",
        turn(
            [
                (0.33, diameter * 0.5 + 0.095),
                (0.33, lip - 0.57),
                (0.39, lip - 0.34),
                (0.61, lip - 0.1),
                (0.817, lip),
                (1.67, lip),
                (1.92, lip - 0.22),
                (2.04, lip - 0.66),
                (2.04, diameter * 0.5 + 0.095),
            ],
            144,
            True,
        ),
        zone="bezel",
    )
    kit.part(
        fixed,
        "fixed collar",
        "lock_metal",
        turn(
            [
                (1.95, size / 2),
                (depth + 1.12, size / 2),
                (depth + 1.12, diameter * 0.5 + 0.126),
                (1.95, diameter * 0.5 + 0.126),
            ],
            128,
            True,
        ),
        zone="bezel",
    )
    kit.part(
        fixed,
        "polished bead",
        "polished",
        turn(
            [
                (0.31, lip - 1.43),
                (0.237, lip - 1.38),
                (0.206, lip - 1.32),
                (0.258, lip - 1.18),
                (0.34, lip - 1.15),
            ],
            128,
            True,
        ),
        zone="bezel",
    )
    kit.part(
        fixed,
        "radial seam",
        "dark_metal",
        turn(
            [
                (0.39, diameter * 0.5 + 0.02),
                (0.39, diameter * 0.5 + 0.12),
                (0.81, diameter * 0.5 + 0.12),
                (0.81, diameter * 0.5 + 0.02),
            ],
            128,
            True,
        ),
        zone="bezel",
    )
    c = ellipse(2, n=40)
    kit.walls(
        fixed,
        "flange",
        [
            xyz(0.34, c * (diameter * 0.5 + 0.11)),
            xyz(2.0, c * (diameter * 0.5 + 0.11)),
            xyz(0.34, c * lip),
            xyz(2.0, c * lip),
        ],
        "bezel",
    )


def make(name="cabinet"):
    if name not in ("cabinet", "chest"):
        raise KeyError(name)
    large = name == "chest"
    kit = Kit(name)
    neck = _grip(kit, large)
    _blade(kit, large, neck)
    _keyway(kit, large, neck)
    kit.dims.update(
        key_length=46.5 if large else 38.0,
        key_width=25.0 if large else 20.0,
        shell_diameter=19.0 if large else 18.0,
        shoulder=-neck,
        nominal_clearance=0.152,
    )
    return kit
