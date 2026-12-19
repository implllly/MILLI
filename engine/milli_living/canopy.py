"""Parametric golden pothos, in mm. Dimensions and assumptions in leaf_assets."""

import math
from functools import lru_cache

import numpy as np

# Table 3, Golden Pothos, HortScience 59(12), 1736–1739 (2024).
LENGTH, WIDTH, AREA, INTERNODE = 136.0, 92.0, 8120.0, 59.0
CENTERS = (
    (26.0, -16.0, 0.0),
    (9.0, 29.0, 0.0),
    (-32.0, 15.0, 0.0),
    (-21.0, -26.0, 0.0),
    (11.0, 0.0, 0.0),
    (23.0, 8.0, 0.0),
    (2.0, -31.0, 0.0),
    (-8.0, 8.0, 0.0),
    (-28.0, -3.0, 0.0),
    (-8.0, -14.0, 0.0),
    (26.0, -4.0, 0.0),
    (-18.0, 29.0, 0.0),
    (5.0, -23.0, 0.0),
    (-26.0, -10.0, 0.0),
)
# Tangents at individual internodes; these are layout choices, not scan data.
DIRECTIONS = (
    ((-18, 37), (-16, 12), (-20, -28), (-10, -51)),
    ((92, 51), (78, 21), (69, -20)),
    ((149, 59), (148, 35), (149, -4), (150, -42)),
    ((-105, 50), (-118, 28), (-120, -15)),
    ((8, 51),),
    ((30, 33), (59, -5)),
    ((-67, 31), (-85, 34)),
    ((143, 73), (13, 72)),
    ((-157, 64), (-158, 44), (-146, 29)),
    ((-148, 76), (-139, 75)),
    ((-15, 82), (-12, 78)),
    ((98, 40), (94, 41)),
    ((-74, 58), (-94, 48)),
    ((-164, 29), (-140, 22)),
)


def direction(az, el=0.0):
    a, t = math.radians(az), math.radians(el)
    return np.array([math.cos(a) * math.cos(t), math.sin(a) * math.cos(t), math.sin(t)])


def vines(side=1):
    return [
        np.cumsum([np.asarray(start)] + [INTERNODE * direction(a, t) for a, t in dirs], axis=0)
        * np.array([1.0, side, 1.0])
        for start, dirs in zip(CENTERS, DIRECTIONS)
    ]


# Vine, node, petiole azimuth and elevation, scale relative to largest
# blade, midrib pitch at base, droop, roll. This is botanical order. The
# presentation order changes with the distribution of senescence on a plant.
ORGANS = (
    (0, 1, 39, 19, 0.81, 4, 74, 14),
    (4, 1, 5, 62, 0.92, 25, 72, 18),
    (0, 2, -54, 24, 0.86, 9, 72, -33),
    (0, 3, 12, -4, 0.77, 1, 84, -19),
    (0, 4, -35, -22, 0.49, 2, 60, -34),
    (1, 1, 60, 62, 1.0, 31, 83, -12),
    (1, 2, 116, 40, 0.90, 15, 83, -26),
    (1, 3, 53, 16, 0.83, 4, 76, -16),
    (2, 1, 103, 82, 0.79, 43, 83, 11),
    (2, 2, 177, 50, 0.93, 30, 79, 19),
    (2, 3, 122, 18, 0.89, 11, 80, 25),
    (2, 4, 173, 2, 0.67, 0, 76, 22),
    (3, 1, -54, 74, 0.84, 35, 77, -35),
    (3, 2, -161, 31, 0.97, 12, 87, 17),
    (3, 3, -89, 14, 0.78, 6, 69, -25),
    (5, 1, 83, 28, 0.74, 15, 94, -6),
    (5, 2, -29, 50, 0.79, 27, 77, -16),
    (6, 1, -15, 13, 0.87, 14, 95, 14),
    (6, 2, -107, 49, 0.72, 33, 73, 19),
    (7, 1, -59, 42, 0.82, 17, 79, 19),
    (7, 2, 52, 53, 0.67, 39, 87, 12),
    (8, 1, 103, 15, 0.71, -4, 75, -17),
    (8, 2, -166, 3, 0.72, 3, 81, -29),
    (8, 3, -116, 43, 0.75, 24, 88, 18),
    (9, 1, 177, 55, 0.69, 12, 93, 24),
    (9, 2, -83, 55, 0.93, 31, 81, 9),
    (10, 1, -19, 24, 0.63, 0, 69, 29),
    (10, 2, -9, 59, 0.79, 19, 81, 10),
    (11, 1, 128, 19, 0.68, 14, 91, 14),
    (11, 2, 104, 38, 0.71, 18, 76, -18),
    (12, 1, -121, 10, 0.75, 7, 87, 21),
    (12, 2, -39, 43, 0.79, 25, 82, -16),
    (13, 1, -132, 13, 0.73, 8, 75, -21),
    (13, 2, 179, -4, 0.76, 9, 81, -17),
)


def surface(i, scale, azimuth, pitch, droop, roll):
    """Cordate lobes curve back past a recessed petiole junction.
    The midrib bends along its arclength, each side twists around that rib.
    """
    u = np.linspace(0.0, 1.0, 25)[:, None]
    v = np.linspace(-1.0, 1.0, 13)[None, :]
    a = np.radians(pitch - droop * u)
    r = np.radians(roll + 13.0 * np.sin(i * 2.6) * u)
    forward = direction(azimuth)
    lateral = direction(azimuth + 90.0)
    up = np.array([0.0, 0.0, 1.0])
    radius = LENGTH * scale * 0.88 / np.radians(droop)
    xx = radius * (np.sin(a[0]) - np.sin(a))
    zz = radius * (np.cos(a) - np.cos(a[0]))
    # Normalize the projected width independently of the selected leaf size.
    w = u**0.65 * (1.0 - u) ** 1.75
    w = (WIDTH / 2) * scale * (0.008 + 0.992 * w / w.max())
    lobe = -scale * LENGTH * 0.119 * np.sin(np.minimum(1, u * 5.9) * math.pi) ** 0.77 * v**2
    # Axial recess for the two rounded basal lobes and a narrow acuminate tip.
    lobe -= scale * LENGTH * 0.067 * np.exp(-(((u - 0.11) / 0.145) ** 2)) * np.abs(v) ** 1.3
    side = w * v * (1 + 0.044 * np.sin(i + 5 * u) * v + 0.017 * np.cos(29 * u + i) * v * v)
    fold = w * (0.24 * np.abs(v) - 0.37 * v**2 + 0.069 * np.cos(15 * u + i) * v**3)
    fold += 0.79 * np.cos(46 * u - 6 * np.abs(v)) * (1 - v**4)
    fold += 0.46 * np.sin(37 * u + 2 * v + i) * v * v
    along = xx + lobe
    across = side * np.cos(r) - fold * np.sin(r) + 3.4 * scale * np.sin(4 * u + i) * u
    height = zz + side * np.sin(r) + fold * np.cos(r)
    grid = along[..., None] * forward + across[..., None] * lateral + height[..., None] * up
    return grid - grid[0, 6]


@lru_cache(maxsize=10)
def surfaces(side=1, pattern=0):
    if pattern:
        native = list(surfaces(side, 0))
        native[0], native[pattern] = native[pattern], native[0]
        return native
    stems = vines(side)
    out = []
    for i, (vi, n, a, t, s, p, d, r) in enumerate(ORGANS):
        start = stems[vi][n]
        length = 80.0 + (7 * i) % 11
        stalk = length * direction(side * a, t)
        grid = surface(i, s, a + 9 * math.sin(3 * i + 0.44), p, d, r)
        if side == -1:
            # Reverse columns as well so the upper cuticle stays uppermost.
            grid = grid[:, ::-1] * np.array([1.0, -1.0, 1.0])
        out.append((start, stalk, grid))
    return out


def blade_surface(grid):
    """Evaluate one uniform cubic B-spline sheet for both lamina and veins."""
    for _ in range(2):
        end = 2 * (grid.shape[0] - 1)
        x = np.arange(end + 1) * 0.5
        j = np.minimum(x.astype(int), grid.shape[0] - 2)
        u = (x - j)[:, None, None]
        p = np.concatenate((2 * grid[:1] - grid[1:2], grid, 2 * grid[-1:] - grid[-2:-1]))
        smoothed = (
            (1 - u) ** 3 * p[j]
            + (4 - 6 * u**2 + 3 * u**3) * p[j + 1]
            + (1 + 3 * u + 3 * u**2 - 3 * u**3) * p[j + 2]
            + u**3 * p[j + 3]
        ) / 6.0
        grid = smoothed.swapaxes(0, 1)
    return grid
