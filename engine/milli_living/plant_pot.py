"""Free-standing planter. All dimensions are in mm. See leaf_assets/POT.md."""

import math

import numpy as np

HEIGHT = 120.0
SOIL_Z = 105.0
BASE_RADIUS = 55.0
TOP_RADIUS = 75.0
RIBS = 64
RELIEF = 1.2


def outer(z):
    return BASE_RADIUS + (TOP_RADIUS - BASE_RADIUS) * z / HEIGHT


def cavity(z):
    # printed-planter-scad modules/insert.scad, custom 130/90/112 insert.
    return np.interp(z, (8.0, 112.0, 114.0, HEIGHT), (48.0, 68.0, 65.3, 65.3))


def _inertia():
    # Axisymmetric thin slices. Assumed bulk densities in kg per cubic mm.
    dz = 0.25
    z = np.arange(dz / 2, HEIGHT, dz)
    inner2 = np.where(z < 3.0, 0.0, cavity(z) ** 2)
    outer2 = outer(z) ** 2
    shell = math.pi * dz * (outer2 - inner2) * 1.78e-6
    fill = math.pi * dz * np.where(z < SOIL_Z, inner2, 0.0) * 0.62e-6
    mass = shell + fill
    total = mass.sum()
    centre = np.dot(z, mass) / total
    polar = 0.5 * np.sum(shell * (outer2 + inner2) + fill * inner2)
    transverse = 0.5 * polar + np.dot(mass, (z - centre) ** 2 + dz * dz / 12)
    return total, centre, np.sqrt(np.array([transverse, transverse, polar]) / total)


def pot(world, xy, yaw_rad):
    from .parts import arc, body, box, cylinder, inertia
    from .roster import FIXED, HANDS, PART, yaw

    node = body(world, "sapling/soil", (*xy, 0.025), yaw_rad, free=True)
    mass, centre, radii = _inertia()
    inertia(node, mass, (0.0, 0.0, centre), radii)
    kw = dict(category=PART, mask=PART | FIXED | HANDS, mu=0.61, ref=0.002)
    cylinder(node, "pot/base", (0.0, 0.0, 1.5), BASE_RADIUS - 0.7, 3.0, **kw)
    # Inclined convex facets follow the side rather than a stack of steps.
    # Their lower outer corners stop above the foot's contact plane.
    slope = math.atan((TOP_RADIUS - BASE_RADIUS) / HEIGHT)
    c, s = math.cos(slope), math.sin(slope)
    lean = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    z0, z1 = 0.60, SOIL_Z
    z = (z1 + z0) / 2
    count, width = 36, 7.0
    r = outer(z) - width * c / 2.0
    chord = 2 * outer(z1) * math.tan(math.pi / count)
    for i in range(count):
        a = i * math.tau / count
        box(
            node,
            f"pot/wall/{i}",
            (r * math.cos(a), r * math.sin(a), z + width * s / 2),
            (width, chord, (z1 - z0) / c),
            Q=yaw(a) @ lean,
            **kw,
        )
    # Fill is a single packed volume. The lip stays open above the soil.
    cylinder(
        node, "pot/fill", (0.0, 0.0, (SOIL_Z + 84.0) / 2), cavity(SOIL_Z) + 0.1, SOIL_Z - 84.0, **kw
    )
    arc(node, "pot/ledge", cavity(SOIL_Z), outer(109.0), SOIL_Z, 113.0, step=10.0, **kw)
    arc(node, "pot/rim", cavity(HEIGHT), outer(118.0), 113.0, HEIGHT, step=10.0, **kw)
    return node
