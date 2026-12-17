"""Cycles geometry in the local millimetre frame of the mobile planter."""

from math import cos, sin, sqrt, tau

import numpy as np
from artkit import frame, mesh, paint
from canopy import CENTERS
from plant_pot import HEIGHT, RELIEF, RIBS, SOIL_Z, cavity, outer


def _kiln():
    """Two spatial scales of firing variation over artkit's fine clay grain."""
    clay = paint(
        "pot fired clay", "bd6847", 0.77, grain=0.087, scale=0.63, stretch=(1.0, 1.0, 1.36)
    )
    net = clay.node_tree
    source = net.nodes.new("ShaderNodeTexCoord").outputs["Generated"]
    base = net.nodes.get("Principled BSDF").inputs["Base Color"]
    current = base.links[0].from_socket
    for scale, low, high in (
        (5.0, (0.70, 0.58, 0.53), (1.21, 1.31, 1.38)),
        (132.0, (0.74, 0.72, 0.71), (1.20, 1.21, 1.19)),
    ):
        noise = net.nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = scale
        noise.inputs["Detail"].default_value = 4.0
        net.links.new(source, noise.inputs["Vector"])
        band = net.nodes.new("ShaderNodeValToRGB")
        left, right = band.color_ramp.elements
        left.position, right.position = 0.28, 0.72
        left.color, right.color = (*low, 1.0), (*high, 1.0)
        net.links.new(noise.outputs["Fac"], band.inputs[0])
        mix = net.nodes.new("ShaderNodeMixRGB")
        mix.blend_type = "MULTIPLY"
        mix.inputs[0].default_value = 0.72
        net.links.new(current, mix.inputs[1])
        net.links.new(band.outputs[0], mix.inputs[2])
        current = mix.outputs[0]
    net.links.new(current, base)


def _vessel(parent):
    # Profile from underside to outside, over the rolled lip and down to
    # the inside floor. The groove depth tapers out under the rim band.
    rings = [
        (5.0, 0.5, 0.0),
        (49.0, 0.5, 0.0),
        (50.0, 0.4, 0.0),
        (51.0, 0.0, 0.0),
        (53.4, 0.0, 0.0),
        (54.3, 0.26, 0.0),
        (54.9, 0.8, 0.0),
    ]
    for z, score, fade in (
        (1.5, 0.04, 0.0),
        (3.0, 0.0, 0.0),
        (4.8, 0.0, 0.0),
        (5.2, 0.34, 0.0),
        (5.7, 0.34, 0.0),
        (6.2, 0.0, 0.0),
        (7.8, 0.0, 0.0),
        (10.0, 0.0, 0.56),
        (13.0, 0.0, 1.0),
        (55.0, 0.0, 1.0),
        (91.0, 0.0, 1.0),
        (94.0, 0.0, 0.55),
        (96.0, 0.0, 0.0),
        (97.0, 0.0, 0.0),
        (97.7, 0.60, 0.0),
        (98.5, 0.64, 0.0),
        (99.1, 0.0, 0.0),
        (100.4, 0.0, 0.0),
        (100.9, 0.24, 0.0),
        (101.3, 0.24, 0.0),
        (101.8, 0.0, 0.0),
        (106.0, 0.0, 0.0),
        (111.0, 0.0, 0.0),
        (115.0, 0.0, 0.0),
        (117.4, 0.0, 0.0),
    ):
        rings.append((outer(z) - score, z, fade))
    rings += [
        (74.5, 118.0, 0.0),
        (74.25, 118.7, 0.0),
        (73.7, 119.36, 0.0),
        (72.9, 119.85, 0.0),
        (71.8, HEIGHT, 0.0),
        (68.0, HEIGHT, 0.0),
        (67.0, 119.86, 0.0),
        (66.25, 119.5, 0.0),
        (65.6, 118.8, 0.0),
        (65.3, 117.9, 0.0),
        (65.3, 114.0, 0.0),
        (68.0, 112.0, 0.0),
        (cavity(109.0), 109.0, 0.0),
        (cavity(SOIL_Z), SOIL_Z, 0.0),
        (48.0, 8.0, 0.0),
        (48.0, 3.0, 0.0),
        (5.0, 3.0, 0.0),
    ]
    n = RIBS * 8
    ang = np.arange(n) * tau / n
    # Rounded V cuts catch glancing light without using a painted stripe.
    cut = RELIEF * (0.5 + 0.5 * np.cos(RIBS * ang)) ** 1.65
    vertices = []
    for radius, z, amount in rings:
        r = radius - cut * amount
        vertices.extend(zip(r * np.cos(ang), r * np.sin(ang), np.full(n, z)))
    faces = [
        (j * n + i, j * n + (i + 1) % n, (j + 1) * n + (i + 1) % n, (j + 1) * n + i)
        for j in range(len(rings) - 1)
        for i in range(n)
    ]
    last = (len(rings) - 1) * n
    faces.extend([tuple(reversed(range(n))), tuple(range(last, last + n))])
    shell = mesh(parent, "pot fired clay", vertices, faces, smooth=43.0, name="Planter profile")
    # The unglazed inside darkens where damp soil touches the wall.
    shell.data.materials.append(paint("pot damp clay", "88482f", 0.88, grain=0.096, scale=0.72))
    for f in list(shell.data.polygons)[(len(rings) - 5) * n :]:
        f.material_index = 1


def _earth(x, y):
    # Mounds and low troughs, with a shallow depression at the wall.
    mound = sum(2.3 / (1.0 + ((x - a) ** 2 + (y - b) ** 2) / 54.0) for a, b, _ in CENTERS)
    return (
        SOIL_Z
        + 0.75 * sin(0.093 * x + 0.045 * y) * cos(0.12 * y)
        + 0.52 * sin(0.26 * y - 0.14 * x)
        + 0.32 * cos(0.36 * x) * sin(0.44 * y)
        - 1.15 * ((x * x + y * y) / 67**2) ** 5
        + mound
    )


def _loam(parent, rng):
    n, rings = 156, 46
    verts = [(0.0, 0.0, _earth(0.0, 0.0))]
    faces = []
    for j in range(rings):
        r = (j + 1) * (cavity(SOIL_Z) + 0.55) / rings
        for i in range(n):
            a = tau * (i + 0.18 * (j % 2)) / n
            x, y = r * cos(a), r * sin(a)
            verts.append((x, y, _earth(x, y) + rng.uniform(-0.29, 0.29)))
            k, q = 1 + j * n + i, 1 + j * n + (i + 1) % n
            faces.append((k, q, q - n, k - n) if j else (k, q, 0))
    mesh(parent, "pot loam", verts, faces, smooth=True, name="Compost surface")


def _grit(parent, rng, kind, count, size, aspect, depth):
    # Batched irregular particles. Each grain intersects the underlying
    # soil so that the texture stays bonded to the root ball during motion.
    verts, faces = [], []
    for _ in range(count):
        r = sqrt(rng.uniform(16.0, 63.5**2))
        a, twist = rng.uniform(0.0, tau, 2)
        x, y = r * cos(a), r * sin(a)
        z = _earth(x, y) - 0.16
        radius = rng.uniform(*size)
        u = radius * aspect
        v = radius * rng.uniform(0.65, 1.0)
        h = radius * depth
        co, si = cos(twist), sin(twist)
        base = len(verts)
        verts.extend([(x + 0.10 * u * co, y + 0.10 * u * si, z + h), (x, y, z - max(h, 0.6))])
        for k in range(6):
            t = tau * (k + rng.uniform(-0.17, 0.17)) / 6
            l = rng.uniform(0.76, 1.18)
            dx, dy = l * u * cos(t), l * v * sin(t)
            verts.append(
                (x + co * dx - si * dy, y + si * dx + co * dy, z + h * rng.uniform(0.0, 0.64))
            )
            i, j = base + 2 + k, base + 2 + (k + 1) % 6
            faces.extend([(base, i, j), (base + 1, j, i)])
    mesh(parent, kind, verts, faces, smooth=52.0, name=kind)


def build():
    parent = frame("sapling/soil")
    # Stable object-space grain keeps each camera and replay frame coherent.
    _kiln()
    paint("pot loam", "493226", 0.90, grain=0.91, scale=1.15, pebble=True)
    paint("pot dark crumbs", "30211a", 0.86, grain=0.30, scale=0.41)
    paint("pot fine grit", "694834", 0.86, grain=0.19, scale=0.27)
    paint("pot bark", "875437", 0.81, grain=0.14, scale=0.49)
    paint("pot pumice", "c6bca6", 0.88, grain=0.18, scale=0.31)
    rng = np.random.default_rng(71309)
    _vessel(parent)
    _loam(parent, rng)
    _grit(parent, rng, "pot dark crumbs", 670, (0.65, 2.1), 1.12, 0.84)
    _grit(parent, rng, "pot fine grit", 770, (0.43, 1.47), 1.06, 0.94)
    _grit(parent, rng, "pot bark", 186, (0.72, 1.54), 2.16, 0.61)
    _grit(parent, rng, "pot pumice", 98, (0.60, 1.55), 1.17, 0.93)
