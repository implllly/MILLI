"""A transparent film whose mouth follows the 17 independently loaded stations."""

import numpy as np
from artkit import frame, mesh, paint, slab
from mathutils import Quaternion, Vector
from zip_section import (
    COUNT,
    HALF,
    LENGTH,
    MOUTH,
    SOCKET,
    SPAN,
    WEB,
    WIDTH,
    X,
    clasp,
    rib,
)

MOVING = []
TRACKS = []


def _skin(name, colour, rough, opacity):
    material = paint(name, colour, rough, coat=0.34, grain=0.014, scale=0.37, ior=1.51)
    net = material.node_tree
    base = net.nodes.get("Principled BSDF")
    clear = net.nodes.new("ShaderNodeBsdfTransparent")
    clear.inputs[0].default_value = (0.962, 0.98, 0.982, 1.0)
    mix = net.nodes.new("ShaderNodeMixShader")
    if name == "zip film":
        # Thin plastic reflects the side window predominantly at the folds.
        base.inputs["Transmission Weight"].default_value = 0.75
        base.inputs["Coat Weight"].default_value = 0.52
        base.inputs["Coat Roughness"].default_value = 0.06
        f = net.nodes.new("ShaderNodeFresnel")
        f.inputs[0].default_value = 1.51
        add = net.nodes.new("ShaderNodeMath")
        add.operation = "ADD"
        add.inputs[1].default_value = opacity
        net.links.new(f.outputs[0], add.inputs[0])
        net.links.new(add.outputs[0], mix.inputs[0])
    else:
        mix.inputs[0].default_value = opacity
    net.links.new(clear.outputs[0], mix.inputs[1])
    net.links.new(base.outputs[0], mix.inputs[2])
    net.links.new(mix.outputs[0], net.nodes.get("Material Output").inputs["Surface"])


def _section(parent, material, width, profile, y):
    # One rendered pole per profile corner. Both rows use the simulation
    # drawing, including the different inside and outside hook reaches.
    vs = [(x, y + b, z) for x in (-width / 2, width / 2) for b, z in profile]
    n = len(profile)
    faces = [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n))]
    faces.extend((j, (j + 1) % n, (j + 1) % n + n, n + j) for j in range(n))
    mesh(parent, material, vs, faces, smooth=25.0)


def _sheet(p, k, xx, yy, offset=0.0, lift=1.0, moving=True):
    xx = np.asarray(xx)
    x, y = np.meshgrid(xx, yy)
    nx = len(xx)
    i = np.arange((len(yy) - 1) * nx)
    a = i[(i + 1) % nx != 0]
    faces = np.column_stack((a, a + 1, a + nx + 1, a + nx))
    x, y = x.ravel(), y.ravel()
    # Creases converge on the two side welds. Keep the heat seal flat.
    edge = np.clip((WIDTH / 2 - np.abs(x)) / 5.0, 0.0, 1.0) * np.clip(
        (y + LENGTH / 2) / 6.0, 0.0, 1.0
    )
    rumple = (
        0.133 * np.sin(x * 0.163 + y * 0.086)
        + 0.054 * np.sin(0.317 * x - 0.291 * y)
        + 0.019 * np.sin(x * 0.231 + 0.9 * y)
        + 0.083 * np.cos(0.058 * x + 0.263 * y + 1.3)
    )
    for s in (-1, 1):
        u = WIDTH / 2 - s * x
        for slope, py in ((0.71, -42.0), (-0.55, 29.0), (-0.18, 49.0), (0.27, -62.0)):
            q = y - py - u * slope + 0.91 * np.sin(u * 0.19)
            rumple += 0.90 * np.exp(-np.square(q / (0.49 + u * 0.066)) - u * 0.032)
    for dy, dx, spread in ((14.0, 0.45, 1.32), (-11.0, -0.22, 0.83), (-35.0, 0.156, 1.29)):
        rumple += 0.37 * np.exp(-np.square((y - dy - dx * x + 0.87 * np.sin(0.213 * x)) / spread))
    mouth = np.exp(-np.maximum(0.0, MOUTH - y) / 7.35)
    wrinkle = 0.48 + rumple
    z = (
        0.071
        + offset
        + edge
        * lift
        * (
            wrinkle * (1.0 - mouth)
            + np.maximum(y - MOUTH, 0.0) * 0.045 * (1.0 + 0.46 * np.sin(0.17 * x))
        )
    )
    coupling = edge * mouth * lift
    v = np.column_stack((x, y, z))
    obj = mesh(p, k, v, faces, smooth=True)
    if moving:
        MOVING.append((obj, v, coupling))


def _sweep(parent, profile, keys):
    """Loft the extrusion through the physical stations, including both ends."""
    xx = np.r_[-SPAN / 2, X, SPAN / 2]
    yz = np.asarray(profile)
    n = len(yz)
    verts = np.array([(x, y, z) for x in xx for y, z in yz])
    a = (len(xx) - 1) * n
    faces = [tuple(range(n - 1, -1, -1)), tuple(range(a, a + n))]
    for j in range(0, a, n):
        for k in range(n):
            i = j + (k + 1) % n
            faces.append((j + k, i, i + n, j + k + n))
    obj = mesh(parent, "zip teal", verts, faces, smooth=25.0)
    TRACKS.append((obj, verts, keys))


def build():
    MOVING.clear()
    TRACKS.clear()
    p = frame("pouch")
    _skin("zip film", "dce6e6", 0.108, 0.202)
    _skin("zip weld", "e1eeeb", 0.267, 0.34)
    _skin("zip frost", "eeece4", 0.47, 0.71)
    _skin("zip ridge", "81cac8", 0.21, 0.61)
    paint("zip teal", "258e88", 0.26, coat=0.21, glass=0.22)
    paint("zip mineral", "275589", 0.24, coat=0.28, glass=0.24)
    paint("zip ink", "657776", 0.56)
    xx = np.linspace(-WIDTH / 2, WIDTH / 2, 259)
    yy = np.linspace(-LENGTH / 2, LENGTH / 2, 229)
    _sheet(p, "zip film", xx[::2], yy[::2], -0.03, 0.0, False)
    _sheet(p, "zip film", xx, yy)
    for s in (-1, 1):
        side = s * (WIDTH / 2 - 1.39)
        _sheet(p, "zip weld", side + np.linspace(-1.29, 1.29, 5), yy, 0.035)
        slab(
            p, "zip mineral", (0, MOUTH + s * (WEB - 0.105), 0.62), (SPAN, 0.21, 0.81), 0.06, 0.025
        )
        _section(p, "zip mineral", SPAN, rib(s), MOUTH)
    _sheet(p, "zip weld", xx, np.linspace(-LENGTH / 2, -LENGTH / 2 + 1.2, 4), 0.025)
    row = tuple(f"seam/{i}" for i in range(COUNT))
    _sweep(p, [(-HALF, -0.144), (HALF, -0.144), (HALF, 0.0), (-HALF, 0.0)], row)
    for s in (-1, 1):
        names = tuple(name + f"/leaf{s}" for name in row)
        _sweep(p, clasp(s), names)
        _sweep(
            p,
            [
                (s * y, z)
                for y, z in [
                    (SOCKET, -0.965),
                    (SOCKET + 0.25, -0.965),
                    (SOCKET + 0.25, -0.115),
                    (SOCKET, -0.115),
                ]
            ],
            names,
        )
    for j in (3.4, 4.25, 5.1, 6.8, 7.65, 8.5):
        _sheet(p, "zip ridge", xx, np.array([-0.12, 0.0, 0.12]) + MOUTH + j, 0.081)
    # Blank writable panel, offset from the crimped edge.
    _sheet(p, "zip frost", np.linspace(-48.0, 48.0, 99), np.linspace(-9.0, 16.0, 30), 0.041)
    for j in (-3.4, 7.5):
        _sheet(p, "zip ink", np.linspace(-42.0, 42.0, 89), np.array([j, j + 0.28]), 0.074)


def update(poses):
    pos, quat = poses["pouch"]
    inv = Quaternion(quat).inverted()
    points = (
        np.array([tuple(inv @ (Vector(poses[f"seam/{i}"][0]) - Vector(pos))) for i in range(COUNT)])
        * 1000.0
    )
    for obj, v, keys in TRACKS:
        path = (
            np.array([tuple(inv @ (Vector(poses[key][0]) - Vector(pos))) for key in keys]) * 1000.0
        )
        co = v.copy()
        for j in (1, 2):
            co[:, j] += np.interp(v[:, 0], X, path[:, j])
        obj.data.vertices.foreach_set("co", (co * 0.001).astype(np.float32).ravel())
        obj.data.update()
    for obj, v, w in MOVING:
        co = v.copy()
        co[:, 1] += w * np.interp(v[:, 0], X, points[:, 1] - MOUTH)
        co[:, 2] += w * np.interp(v[:, 0], X, points[:, 2] - 0.07)
        obj.data.vertices.foreach_set("co", (co * 0.001).astype(np.float32).ravel())
        obj.data.update()
