"""Right earbud study in the mounting frame of an AirPods Pro 2 ear tip.

Front, side and bottom projections are measured in a normalized 1080 wide
page coordinate system. The table is a compact manual section fit, not an
Apple solid. All 3-D coordinates and contact dimensions are in mm.
"""

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from .modelkit import (
    UP,
    Kit,
    ellipse,
    joined,
    loft,
    logtube,
    orient,
    xyz,
)

SCALE = 30.9 / (376.777 - 129.115)
PLANE = np.array([-4.330746, -14.571772, 18.524513])
OUT = np.array([-0.57144675, -0.72536762, -0.38378436])
LONG = np.array([-0.58321270, 0.02995941, 0.81176683])
SHORT = np.cross(OUT, LONG)
FACE = Rotation.from_matrix(np.column_stack([OUT, LONG, SHORT])).as_matrix()
# At each station, the first two points describe the front and rear rail
# in side view. The final columns are frontal centre, width and skew.
RAILS = np.array(
    [
        # v0,z0, v1,z1, u, span, skew
        [497.4, 376.71, 500.4, 376.71, 224.31, 3.33, 0.0],
        [487.4, 375.84, 510.4, 375.84, 224.31, 24.19, 0.0],
        [481.4, 374.18, 516.6, 374.18, 224.31, 34.19, 0.0],
        [477.31, 371.91, 520.53, 371.91, 224.31, 39.25, 0.0],
        [474.3, 367.7, 523.5, 367.7, 224.31, 43.52, 0.0],
        [473.35, 363.37, 524.27, 363.37, 224.31, 45.61, 0.0],
        [473.25, 352.59, 524.27, 352.59, 224.31, 46.69, 0.0],
        [473.23, 341.6, 524.27, 341.6, 224.88, 45.68, 0.0],
        [473.23, 326.12, 524.27, 326.12, 225.29, 44.88, 0.0],
        [473.23, 303.46, 524.27, 303.46, 225.35, 44.68, 0.0],
        [473.23, 287.61, 524.27, 287.61, 225.04, 45.53, 0.0],
        [473.17, 274.73, 524.25, 269.93, 224.53, 46.81, 0.0],
        [472.71, 259.08, 523.34, 248.62, 224.81, 52.17, 0.82],
        [470.73, 249.61, 519.23, 226.34, 226.4, 62.91, 1.94],
        [466.37, 245.12, 510.7, 204.32, 228.79, 80.08, 3.1],
        [459.81, 243.76, 497.87, 185.28, 230.61, 97.11, 4.3],
        [450.71, 247.05, 482.282, 169.64, 233.94, 114.42, 6.18],
        [440.55, 255.01, 462.35, 152.41, 235.97, 129.21, 8.62],
        [431.51, 260.48, 441.72, 136.62, 235.22, 140.46, 9.68],
        [424.92, 263.36, 428.81, 130.75, 234.42, 144.34, 10.44],
        [415.12, 265.76, 418.22, 129.46, 233.62, 145.06, 9.41],
        [402.94, 265.05, 405.16, 131.47, 231.66, 141.32, 6.23],
        [390.34, 260.38, 391.01, 139.24, 228.18, 131.17, 3.23],
        [378.21, 250.15, 379.48, 151.68, 223.26, 114.56, 1.54],
        [369.39, 235.47, 371.47, 168.95, 220.04, 93.24, 1.3],
        [365.31, 222.68, 366.28, 187.73, 216.71, 62.79, 0.69],
        [363.71, 213.93, 363.89, 200.16, 213.57, 31.76, 0.0],
        [363.57, 209.43, 363.609, 205.04, 212.71, 12.71, 0.0],
        [363.54, 207.82, 363.545, 206.53, 212.49, 3.72, 0.0],
    ],
    float,
)
# Avoid uneven parameterization of the bent neck and the small stem cap.
_ARC = np.r_[0, np.cumsum(np.linalg.norm(np.diff(RAILS, axis=0), axis=1) ** 0.72)]
_CURVE = CubicSpline(_ARC, RAILS, axis=0)


def shell(t, theta, *, cut=True):
    a, z, b, w, c, h, s = np.moveaxis(_CURVE(t), -1, 0)
    ca, sa = np.cos(theta), np.sin(theta)
    q = ((a + b) * 0.5 - 498.76) + (b - a) * 0.5 * sa
    r = 376.777 - (z + w) * 0.5 + (z - w) * 0.5 * sa
    u = c - 224.31 + ca * np.sqrt(np.maximum(0.001, h * h * 0.25 - s * s)) + s * sa
    p = (np.stack([u, q, r], -1) * SCALE - PLANE) @ FACE
    if cut:
        # Blend the shell into an inclined, recessed oval seat. The latch
        # and the grille are separate mechanical parts in the face frame.
        x, y, z = np.moveaxis(p, -1, 0)
        radius = ((y / 4.087) ** 2 + (z / 3.483) ** 2) ** 0.5
        blend = np.clip((radius - 0.851) / 0.814, 0.0, 1.0)
        target = -1.213 - 0.591 * np.maximum(0.0, radius - 0.824) ** 2
        falloff = np.clip((radius - 1.42) / 0.461, 0.0, 1.0)
        cap = target + 1.46 * falloff**2
        constrained = 0.5 * (cap + x - np.hypot(x - cap, 0.127))
        x = constrained * blend * blend * (3.0 - 2.0 * blend) + target * (
            1.0 - blend * blend * (3.0 - 2.0 * blend)
        )
        p[..., 0] = np.where((p[..., 0] > -7.0) & (radius < 2.11), x, p[..., 0])
    return p


def grid(n=80, div=5, cut=True):
    t = np.concatenate(
        [np.linspace(a, b, div, endpoint=False) for a, b in zip(_ARC, _ARC[1:])] + [_ARC[-1:]]
    )
    angles = np.arange(n) * np.pi * 2.0 / n
    return shell(t[:, None], angles[None, :], cut=cut)


def _coord(station, degrees):
    return np.interp(station, np.arange(len(_ARC)), _ARC), np.deg2rad(degrees)


def _basis(t, a):
    p = shell(t, a)
    dt = (shell(t + 0.001, a) - p) * 1.0e3
    da = (shell(t, a + 0.0001) - p) * 1.0e4
    n = np.cross(da, dt)
    return p, dt, da, n / np.maximum(1.0e-8, np.linalg.norm(n, axis=-1, keepdims=True))


def _drape(station, angle, axis):
    """Project a small pressed detail into the shell's local tangent chart."""
    t, a = _coord(station, angle)
    p, _, _, n = _basis(t, a)
    x = np.asarray(axis) @ FACE
    x -= n * (n @ x)
    x /= np.linalg.norm(x)
    frame = np.stack([x, np.cross(n, x)], axis=1)

    def wrap(data):
        v, f = data
        u = np.full(len(v), t)
        r = np.full(len(v), a)
        for _ in range(9):
            q, du, dr, N = _basis(u, r)
            e = (q - p) @ frame - v[:, :2]
            L = du @ frame
            R = dr @ frame
            det = L[:, 0] * R[:, 1] - L[:, 1] * R[:, 0]
            u -= np.clip((e[:, 0] * R[:, 1] - e[:, 1] * R[:, 0]) / det, -5.0, 5.0)
            r -= np.clip((L[:, 0] * e[:, 1] - L[:, 1] * e[:, 0]) / det, -0.29, 0.29)
        q, _, _, N = _basis(u, r)
        diff = np.max(np.linalg.norm((q - p) @ frame - v[:, :2], axis=-1))
        if diff > 0.041:
            raise ArithmeticError(f"invalid contour {station} {angle} {diff}")
        return q + N * v[:, 2:3], f

    return wrap


def _plaque(w, h, low, high, exponent=1.0):
    # Concentric support rows preserve curvature across the entire panel.
    r = ellipse(w, h, 64, exponent)
    v, f = loft(
        [xyz(low, r * s) for s in [0.17, 0.34, 0.52, 0.71, 0.89, 0.978]]
        + [xyz(low + (high - low) * 0.38, r), xyz(high - 0.009, r * 0.991)]
        + [xyz(high, r * s) for s in [0.967, 0.86, 0.72, 0.6, 0.46, 0.33, 0.21, 0.1]]
    )
    return orient((v, f), R=UP)


def _housing(k):
    rings = grid(n=112, div=6)
    k.part("bud", "monocoque", "porcelain", loft(rings), zone="housing")
    # Convex lobes track the neck without closing off the concave stem.
    for i, (a, b) in enumerate(
        [(0, 3), (3, 7), (7, 12), (12, 15), (15, 18), (18, 20), (20, 24), (24, 28)]
    ):
        p = rings[6 * a : 6 * b + 1 : 3, ::7].reshape(-1, 3)
        k.convex("bud", f"lobe {i}", p[ConvexHull(p).vertices], "housing", 0.44)
    t = np.linspace(0, 2 * np.pi, 160, endpoint=False)
    seam = 19.46 + 0.362 * np.sin(t) + 0.36 * np.cos(t)
    for i, (u, h) in enumerate(
        [(np.interp(seam, np.arange(len(_ARC)), _ARC), 0.022), (np.full_like(t, _ARC[6]), 0.018)]
    ):
        line = shell(u, t)
        k.part("bud", f"parting line {i}", "seam", logtube(line, h, 8, True), zone="housing")
    # The two sensing windows, the outer stem vent and the metal contacts
    # follow the surface rather than standing on top of flat boxes.
    for name, station, theta, axis, w, h, mat, e in [
        ("skin sensor", 23.97, 41.7, [0.819, 0, 0.574], 5.39, 2.98, "pickup", 0.727),
        ("top pressure vent", 19.18, 104.5, [1.0, 0.071, 0.18], 4.78, 1.78, "acoustic", 0.66),
        ("outer port", 14.0, 96.0, [0.0, 0.0, 1.0], 7.31, 2.86, "acoustic", 0.715),
        ("return L", 4.11, 4.0, [0.0, 1.0, 0.0], 2.179, 1.041, "usb_steel", 0.67),
        ("return R", 4.11, 176.0, [0.0, 1.0, 0.0], 2.179, 1.041, "usb_steel", 0.67),
        ("bottom microphone", 2.123, 81.0, [1.0, 0.0, 0.0], 3.133, 1.077, "acoustic", 0.77),
        ("force strip", 8.91, 191.0, [0.0, 0.0, 1.0], 8.87, 1.716, "opaque_pc", 0.67),
    ]:
        drape = _drape(station, theta, axis)
        k.part(
            "bud",
            name + " rim",
            "opaque_pc" if mat != "usb_steel" else "seal",
            drape(_plaque(w + 0.134, h + 0.139, -0.032, 0.028, e)),
            zone="housing",
        )
        k.part("bud", name, mat, drape(_plaque(w, h, 0.009, 0.052, e)), zone="housing")
        if mat == "acoustic":
            lines = []
            for x in np.arange(-w * 0.456, w * 0.456, 0.195):
                dy = (1.0 - (x / (w * 0.48)) ** (2 if e > 0.82 else 4)) ** 0.5 * h * 0.436
                lines.append(logtube([[x, q, 0.059] for q in np.linspace(-dy, dy, 12)], 0.017, 6))
            k.part("bud", name + " grille", "filter", drape(joined(lines)), zone="housing")
    # Small, shallow stem index on the side away from the user.
    from .notebooks import label

    k.part(
        "bud",
        "ear index",
        "seam",
        _drape(7.84, 23.0, [0, 1.0, 0])(label("R", (0, 0, 0.014), 1.18)),
        zone="housing",
    )


def _oval(profile, n=112, close=True):
    return loft([xyz(x, ellipse(w, h, n=n)) for x, w, h in profile], closed=close)


def _braid(width, height, spacing, radius, x):
    """Two interlaced families of wires. Nothing is painted on a flat disc."""
    parts = []
    for side in [-1, 1]:
        # Bound parallel chords analytically against an ellipse.
        a = np.deg2rad(32.0 + (90 if side < 0 else 0))
        e = np.array([np.cos(a), np.sin(a)])
        f = np.array([-e[1], e[0]])
        q = np.diag(4.0 / np.array([width, height]) ** 2)
        for j in range(-48, 49):
            b = spacing * j * f
            l = 2 * e @ q @ b
            c = b @ q @ b - 1.0
            g = e @ q @ e
            h = l * l - 4 * g * c
            if h < 0.009:
                continue
            t = np.linspace(
                (-l - np.sqrt(h)) / (2 * g),
                (-l + np.sqrt(h)) / (2 * g),
                max(4, int(np.sqrt(h) / g / spacing * 3)),
            )
            points = xyz(
                x + side * radius * 1.091 * np.cos(t * np.pi / spacing) * ((-1) ** j),
                b + t[:, None] * e,
            )
            parts.append(logtube(points, radius, 6))
    return joined(parts)


def _seat(x, w, h, d, n):
    a = ellipse(w, h, n)
    # Two local reliefs, one under each short side of the rim.
    u = np.clip((1.372 - np.abs(a[:, 0])) / 0.364, 0.0, 1.0)
    a[:, 1] -= d * np.sign(a[:, 1]) * u * u * (3.0 - 2.0 * u)
    return xyz(x, a)


def _nozzle(k):
    def add(label, mat, data):
        k.part("bud", label, mat, data, zone="nozzle")

    outer = [
        (-1.408, 7.614, 6.333, 0.0),
        (-1.232, 7.721, 6.477, 0.0),
        (-1.132, 7.583, 6.313, 0.0),
        (-1.077, 7.39, 6.192, 0.0),
        (-1.002, 6.84, 5.63, 0.0),
        (-0.944, 6.621, 5.417, 0.061),
        (-0.863, 6.608, 5.408, 0.224),
        (-0.809, 6.608, 5.408, 0.271),
        (-0.433, 6.608, 5.408, 0.271),
        (-0.348, 6.608, 5.408, 0.199),
        (-0.251, 6.612, 5.416, 0.062),
        (-0.187, 6.612, 5.416, 0.0),
        (-0.087, 6.612, 5.416, 0.0),
        (-0.022, 6.548, 5.352, 0.0),
        (0.0, 6.463, 5.267, 0.0),
    ]
    inner = [
        (0.0, 6.204, 4.992, 0.0),
        (-0.042, 6.119, 4.906, 0.0),
        (-0.198, 6.119, 4.906, 0.0),
        (-0.448, 5.419, 4.026, 0.0),
        (-1.408, 5.07, 3.851, 0.0),
    ]
    add("oval snap flange", "porcelain", loft([_seat(*q, 160) for q in outer + inner], True))
    add(
        "acoustic gasket",
        "seal",
        _oval(
            [
                (-0.322, 6.121, 4.923),
                (-0.085, 6.123, 4.91),
                (-0.063, 6.06, 4.837),
                (-0.063, 5.821, 4.642),
                (-0.154, 5.738, 4.576),
                (-0.325, 5.694, 4.581),
            ]
        ),
    )
    add(
        "mesh bed",
        "acoustic",
        _oval([(-1.33, 5.063, 3.917), (-0.257, 5.743, 4.622), (-0.186, 5.791, 4.681)], 96, False),
    )
    add("speaker mesh", "filter", _braid(5.891, 4.763, 0.156, 0.024, -0.125))
    # Axial segmentation retains the undercut. Eight coarse cylinders or a
    # single convex hull would seal these features.
    rings = [outer[i] for i in [0, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 14]]
    for j, (a, b) in enumerate(zip(rings, rings[1:])):
        # Only a fraction of the profile contains latch reliefs.
        def inside(r):
            return _seat(r[0], 5.871, 4.396, 0.0, 44)

        cells = [_seat(*a, 44), _seat(*b, 44), inside(b), inside(a)]
        k.walls("bud", f"snap-{j}", cells, "nozzle")
    k.convex(
        "bud",
        "filter guard",
        _oval([(-1.421, 5.968, 4.615), (-0.09, 5.972, 4.705)], 40, False)[0],
        "nozzle",
        0.36,
    )


def _clip(k, side):
    name = "tab_A" if side == 1 else "tab_B"
    # A rounded projecting tooth is cut into the inner surface. The carrier
    # sits on a separate radial joint during the fit test.
    profile = [
        (-0.947, 2.944),
        (-0.927, 2.844),
        (-0.825, 2.785),
        (-0.711, 2.608),
        (-0.668, 2.548),
        (-0.591, 2.532),
        (-0.533, 2.546),
        (-0.441, 2.613),
        (-0.336, 2.795),
        (-0.214, 2.961),
        (0.329, 3.018),
        (0.396, 3.101),
        (0.396, 3.222),
        (0.302, 3.273),
        (-0.777, 3.231),
        (-0.891, 3.173),
    ]
    # Cross sections follow the elliptical collar over a 1.70 mm wide tab.
    import trimesh
    from shapely.geometry import Polygon

    pg = Polygon(profile)
    v, tri = trimesh.creation.triangulate_polygon(pg, engine="earcut")
    offset = np.linalg.norm(v[:, None] - np.array(profile)[None, :], axis=2)
    if offset.min(1).max() > 1.0e-9:
        raise ValueError("clip triangulation")
    tri = offset.argmin(1)[tri]

    def arc(t):
        x, z = np.array(profile).T
        angle = t * np.arcsin(0.858 / 3.481)
        return np.stack(
            [x, np.full_like(x, 3.481 * np.sin(angle)), side * z * np.cos(angle)], axis=1
        )

    rows = np.stack([arc(t) for t in np.linspace(-1.0, 1.0, 20)])
    n = len(profile)
    i = np.arange(19 * n).reshape(-1, n)
    j = np.roll(i, -1, axis=1)
    f = np.stack([i, j, j + n, i, j + n, i + n], axis=2).reshape(-1, 3)
    data = trimesh.Trimesh(rows.reshape(-1, 3), np.vstack([f, tri, tri + 19 * n]), process=False)
    data.fix_normals()
    k.part(name, "elastic tooth", "ear_collar", (data.vertices, data.faces), zone="clip")
    # Separate the tooth from its two shoulders to keep the re-entrant
    # relief at the back. A single convex hull bridges the undercut.
    sectors = rows[[0, 3, 6, 9, 12, 16, 19]]
    for i, (a, b) in enumerate(zip(sectors, sectors[1:])):
        for j, span in enumerate(([0, 1, 2, 14, 15], [*range(2, 10), 14], [*range(9, 15)])):
            k.convex(name, f"finger-{i}/{j}", np.vstack([a[span], b[span]]), "clip", 0.21)


def _tip(k):
    def add(label, mat, data, zone="latch"):
        k.part("tip", label, mat, data, zone=zone)

    mouth = [
        (-0.931, 7.789, 6.611),
        (-0.86, 8.018, 6.856),
        (-0.712, 8.112, 6.912),
        (0.284, 8.112, 6.912),
        (0.574, 7.819, 6.466),
        (0.848, 7.41, 6.01),
        (0.916, 6.281, 5.096),
    ]
    bore = [
        (0.916, 5.622, 4.475),
        (0.843, 5.499, 4.394),
        (0.409, 5.498, 4.393),
        (0.273, 5.693, 4.465),
        (0.217, 6.645, 5.428),
        (0.092, 6.929, 5.715),
        (-0.741, 6.953, 5.752),
        (-0.901, 7.222, 6.038),
        (-0.931, 7.467, 6.252),
    ]
    add("inner ring", "ear_collar", _oval(mouth + bore, 144))
    add(
        "ring seat",
        "opaque_pc",
        _oval(
            [
                (0.194, 6.92, 5.677),
                (0.266, 6.847, 5.598),
                (0.253, 5.87, 4.736),
                (0.181, 5.989, 4.847),
            ],
            88,
        ),
    )
    add("wax filter", "laser", _braid(5.65, 4.581, 0.181, 0.029, 0.648))
    for s in [-1, 1]:
        _clip(k, s)
    # The skirt folds back; the outer and the inside lip are not capped cones.
    skin = [
        (-1.331, 12.197, 11.21),
        (-1.307, 12.393, 11.407),
        (-1.25, 12.523, 11.537),
        (-1.121, 12.592, 11.607),
        (-0.419, 12.689, 11.672),
        (0.592, 12.729, 11.722),
        (1.601, 12.684, 11.669),
        (2.561, 12.532, 11.507),
        (3.493, 12.069, 11.051),
        (4.213, 11.495, 10.571),
        (4.964, 10.516, 9.811),
        (5.641, 9.41, 8.912),
        (6.095, 8.267, 7.871),
        (6.341, 7.187, 6.851),
        (6.386, 6.493, 6.079),
        (6.329, 5.976, 5.543),
        (6.117, 5.571, 5.078),
        (5.89, 5.418, 4.823),
        (5.351, 5.319, 4.596),
        (3.834, 5.329, 4.448),
        (1.669, 5.399, 4.374),
        (0.904, 5.552, 4.39),
        (0.754, 5.769, 4.485),
        (0.701, 6.961, 5.681),
        (0.492, 7.712, 6.424),
        (0.242, 8.132, 6.977),
        (0.526, 8.227, 7.018),
        (0.877, 7.927, 6.662),
        (1.347, 7.059, 5.991),
        (2.15, 6.828, 5.942),
        (3.252, 6.873, 6.107),
        (4.037, 7.038, 6.385),
        (4.788, 7.57, 6.881),
        (5.054, 7.852, 7.198),
        (5.21, 8.193, 7.483),
        (5.274, 8.504, 7.844),
        (5.131, 8.979, 8.314),
        (4.674, 9.758, 8.956),
        (3.949, 10.604, 9.648),
        (3.278, 11.165, 10.119),
        (2.381, 11.606, 10.683),
        (1.517, 11.812, 10.843),
        (0.524, 11.821, 10.871),
        (-0.488, 11.785, 10.79),
        (-1.032, 11.764, 10.763),
        (-1.198, 11.88, 10.866),
        (-1.288, 12.006, 11.018),
    ]

    # Fit two independent outer-envelope measurements using extension and
    # cant of the silicone beyond the rigid collar. This is not a measured
    # mould. The flange, bore, snap teeth and the mounting plane do not move.
    def fitted(points):
        s = points.copy()
        t = np.maximum(0.0, s[:, 0] - 0.916)
        s[:, 0] -= 0.10193132 * t
        s[:, 2] += 0.17922975 * t
        return s

    v, f = _oval(skin, 128)
    add("rolled silicone skirt", "ear_silicone", (fitted(v), f), "skirt")
    for i, (aa, bb) in enumerate(
        [
            ((mouth[0], mouth[2]), (bore[8], bore[6])),
            ((mouth[2], mouth[3]), (bore[6], bore[5])),
            ((mouth[3], mouth[5]), (bore[3], bore[0])),
        ]
    ):
        k.walls(
            "tip",
            f"collar-{i}",
            [xyz(x, ellipse(w, h, 44)) for x, w, h in [*aa, *bb]],
            "latch",
            0.285,
        )
    for i, (a, b, c, d) in enumerate(
        [(0, 6, 42, 45), (6, 10, 37, 42), (10, 14, 34, 37), (14, 17, 17, 20), (25, 34, 18, 22)]
    ):
        k.walls(
            "tip",
            f"skirt-{i}",
            [
                fitted(xyz(x, ellipse(w, h, 56 if i == 0 else 24)))
                for x, w, h in [skin[a], skin[b], skin[c], skin[d]]
            ],
            "skirt",
            0.755,
        )


def make():
    k = Kit("pods")
    _housing(k)
    _nozzle(k)
    _tip(k)
    k.dims.update(
        shell_height=30.9,
        with_tip_nominal=[21.8, 24.0, 30.9],
        stem_width=5.7,
        measured_ellipse=[6.612, 5.416],
        collar_opening=[6.953, 5.752],
        relief_depth=0.271,
        tooth_radial_limit=0.329,
        tip_height=7.717 - 0.10193132 * (6.386 - 0.916),
        nozzle_origin=PLANE.tolist(),
        normal=OUT.tolist(),
        body_frame=FACE.tolist(),
    )
    cloud = np.vstack([s.vertices for s in k.surfaces]) @ FACE.T + PLANE
    # Inspection-only radial displacement of *each* tongue vs. separation,
    # in mm. This is shared by the animation and both geometry checks. It
    # assumes displacement control, not a calibrated force response.
    k.dims["tab_path_mm"] = [
        [0.0, 0.052, 0.18, 0.32, 0.76, 1.12, 1.29],
        [0.0, 0.059, 0.169, 0.226, 0.223, 0.16, 0.0],
    ]
    k.dims["fitted_envelope"] = np.ptp(cloud, axis=0).tolist()
    return k
