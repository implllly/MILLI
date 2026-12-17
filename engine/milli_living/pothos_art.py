"""Golden pothos Cycles materials and measured-scale leaf surfaces."""

import numpy as np
from artkit import frame, mesh, paint, wire
from canopy import surfaces, vines


def _lamina(i, colour_seed):
    rng = np.random.default_rng(i * 17 + 202 + colour_seed)
    k = f"pothos {i}"
    green = np.array([0.031, 0.158, 0.016]) * rng.uniform(0.69, 1.35)
    if i in (4, 8, 11):
        green *= (2.3, 1.32, 1.3)
    variegated = (0.45, 0.61, 0.085) if i else (0.99, 0.72, 0.041)
    mat = paint(
        k, green, rng.uniform(0.429, 0.523) if i else 0.61, coat=0.044, grain=0.031, scale=0.34
    )
    tree = mat.node_tree
    create, link = tree.nodes.new, tree.links.new
    bs = tree.nodes.get("Principled BSDF")
    bs.inputs["Subsurface Weight"].default_value = 0.035
    bs.inputs["Subsurface Scale"].default_value = 0.00034
    coord = create("ShaderNodeTexCoord")
    noise = create("ShaderNodeTexNoise")
    noise.noise_dimensions = "4D"
    noise.inputs["W"].default_value = float(i) + rng.uniform(-0.55, 0.55)
    noise.inputs["Scale"].default_value = rng.uniform(28.0, 48.0) if i else 58.0
    noise.inputs["Detail"].default_value = 6.0
    noise.inputs["Roughness"].default_value = 0.62
    noise.inputs["Distortion"].default_value = 0.87
    link(coord.outputs["Object"], noise.inputs["Vector"])
    ramp = create("ShaderNodeValToRGB")
    e = ramp.color_ramp.elements
    e[0].position = 0.22
    e[0].color = (*green * 0.47, 1.0) if i else (0.093, 0.045, 0.003, 1.0)
    e[1].position = rng.uniform(0.66, 0.744)
    e[1].color = (*variegated, 1.0)
    if not i:
        e.new(0.356).color = (0.38, 0.237, 0.008, 1.0)
    e.new(0.52).color = (*green, 1.0) if i else (0.84, 0.465, 0.013, 1.0)
    e.new(0.575).color = (*green * 1.19, 1.0) if i else (0.92, 0.533, 0.015, 1.0)
    e.new(0.619).color = (
        *((green * 0.6 + np.array(variegated) * 0.42) if i else (0.96, 0.62, 0.029)),
        1.0,
    )
    link(noise.outputs["Fac"], ramp.inputs["Fac"])
    color = ramp.outputs["Color"]
    if not i:
        # Chlorosis is strongest away from the base. Dry patches break up the
        # margin and the tip, interpolated in blade coordinates as it bends.
        attr = create("ShaderNodeAttribute")
        attr.attribute_name = "age"
        field = create("ShaderNodeMath")
        field.operation = "ADD"
        link(attr.outputs["Fac"], field.inputs[0])
        link(noise.outputs["Fac"], field.inputs[1])
        edge = create("ShaderNodeValToRGB")
        link(field.outputs["Value"], edge.inputs["Fac"])
        stops = edge.color_ramp.elements
        stops[0].position, stops[1].position = 0.734, 0.96
        dry = create("ShaderNodeMixRGB")
        dry.inputs[2].default_value = (0.185, 0.051, 0.007, 1.0)
        link(edge.outputs["Color"], dry.inputs[0])
        link(color, dry.inputs[1])
        color = dry.outputs[0]
        bs.inputs["Roughness"].default_value = 0.56
    link(color, bs.inputs["Base Color"])
    translucent = create("ShaderNodeBsdfTranslucent")
    mix = create("ShaderNodeMixShader")
    mix.inputs[0].default_value = 0.215
    link(color, translucent.inputs["Color"])
    link(bs.outputs[0], mix.inputs[1])
    link(translucent.outputs[0], mix.inputs[2])
    link(mix.outputs[0], tree.nodes.get("Material Output").inputs["Surface"])
    paint(k + " rib", tuple(green * (2.5, 1.74, 1.55)) if i else (0.73, 0.433, 0.01), 0.54)
    return k


def _vein(parent, k, coords, radius):
    curve = wire(parent, k, coords, radius)
    control = curve.data.splines[0].bezier_points
    for i, p in enumerate(control):
        p.radius = 1.0 - 0.91 * i / (len(control) - 1)


def _smooth(grid):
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


def _blade(i, grid, colour_seed):
    parent = frame(f"leaf{i}/blade")
    k = _lamina(i, colour_seed)
    grid = _smooth(grid)
    n, w = grid.shape[:2]
    faces = [
        (a * w + b, (a + 1) * w + b, (a + 1) * w + b + 1, a * w + b + 1)
        for a in range(n - 1)
        for b in range(w - 1)
    ]
    obj = mesh(parent, k, grid.reshape(-1, 3), faces, smooth=True)
    if not i:
        age = obj.data.attributes.new("age", "FLOAT", "POINT")
        u, v = np.linspace(0.0, 1.0, n)[:, None], np.linspace(-1.0, 1.0, w)[None, :]
        wear = (
            (0.29 + 0.21 * np.sin(18 * u + v)) * v**10
            + 0.76 * u**13
            + 0.05 * np.cos(12 * u - 6 * v)
        )
        rng = np.random.default_rng(colour_seed + 741)
        for _ in range(18):
            x, y = rng.uniform([0.1, -1.0], [0.82, 1.0])
            wear += rng.uniform(0.12, 0.71) * np.exp(
                -(((u - x) / 0.016) ** 2) - ((v - y) / 0.057) ** 2
            )
        age.data.foreach_set("value", wear.ravel().astype(np.float32))
    shell = obj.modifiers.new("Cuticle", "SOLIDIFY")
    shell.thickness = 0.00018
    shell.offset = -1.0
    normal = np.cross(np.gradient(grid, axis=0), np.gradient(grid, axis=1))
    normal /= np.maximum(np.linalg.norm(normal, axis=-1, keepdims=True), 1.0e-8)
    skin = grid + normal * 0.035
    center = w // 2
    _vein(parent, k + " rib", skin[:, center], 0.66)
    for side in (1, -1):
        for a in (2, 6, 12, 18, 24, 30, 36, 40):
            line = []
            for j in range(center):
                t = j / center
                x = a + min(9, n - a - 1) * (1.38 * t - 0.38 * t * t)
                r = int(x)
                strip = skin[:, center + side * j]
                line.append(strip[r] + (x - r) * (strip[r + 1] - strip[r]))
            _vein(parent, k + " rib", line, 0.226)


def build(side, pattern=0, colour_seed=0):
    stem = frame("sapling/stem")
    paint("vine", "62802d", 0.47, grain=0.045, scale=0.55)
    paint("sheath", "91ae48", 0.43, grain=0.023, scale=0.75)
    paint("old sheath", "af9236", 0.65, grain=0.027, scale=0.48)
    paint("node root", "7a5837", 0.75, grain=0.042, scale=0.33)
    for i, vine in enumerate(vines(side)):
        wire(stem, "vine", vine, 2.55)
        for j, p in enumerate(vine[1:]):
            # A small aerial root at each node and a lighter, swollen collar.
            tangent = p - vine[j]
            tangent /= np.linalg.norm(tangent)
            wire(stem, "sheath", [p - 2.1 * tangent, p + 1.55 * tangent], 3.02)
            _vein(
                stem, "node root", [p, p + [-3.0, 2.0, -3.0], p + [-5.0, 3.0, -9.0 - j * 1.5]], 1.12
            )
    for i, (_, offset, grid) in enumerate(surfaces(side, pattern)):
        p = frame(f"leaf{i}/stem")
        material = "sheath" if i else "old sheath"
        wire(
            p,
            material,
            [
                (0.0, 0.0, 0.0),
                offset * 0.35 + [0.0, 0.0, 0.85],
                offset * 0.75 + [0.0, 0.0, 0.72],
                offset,
            ],
            1.24,
        )
        _vein(p, material, [offset * 0.02, offset * 0.18, offset * 0.45 + [0.0, 0.0, 1.65]], 2.1)
        _blade(i, grid, colour_seed)
