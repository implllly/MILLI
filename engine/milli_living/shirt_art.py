"""Simon folded shirt. All folds and stitches use physical garment link frames."""

from math import cos, exp, pi, sin

import numpy as np
from artkit import (
    bead,
    ellipse,
    frame,
    group,
    mesh,
    paint,
    perforate,
    slab,
    typeface,
    wire,
)
from mathutils import Quaternion, Vector

BLUE = "Oxford cotton"
NAVY = "Oxford reverse"
TAPE = "Oxford facing"
SEAM = "Oxford thread"
RIM = "Oxford buttonhole"
PEARL = "Pearlescent button"
STITCH = "Cotton button thread"
BOUND = "Oxford bound facing"
PANELS = {}
CORDS = {-1: [], 1: []}


def materials():
    for name, col in [(BLUE, "4e748e"), (NAVY, "39546a"), (TAPE, "527992"), (BOUND, "527992")]:
        fabric = paint(
            name,
            col,
            0.75,
            grain=0.106,
            scale=173.0,
            texture="fabric_pattern_07",
            tint=True,
            sheen=0.25,
        )
        # Dyed warp yarn in a narrow woven stripe. Local coordinates keep
        # every stripe registered as the panel and cuff folds move.
        net = fabric.node_tree
        bs = net.nodes.get("Principled BSDF")
        original = bs.inputs["Base Color"].links[0].from_socket
        uv = net.nodes.new("ShaderNodeTexCoord")
        wave = net.nodes.new("ShaderNodeTexWave")
        wave.bands_direction = "X"
        wave.inputs["Scale"].default_value = 146.0
        wave.inputs["Distortion"].default_value = 0.41
        wave.inputs["Detail Scale"].default_value = 4.0
        ramp = net.nodes.new("ShaderNodeValToRGB")
        ramp.color_ramp.elements[0].position = 0.912
        ramp.color_ramp.elements[1].position = 0.955
        ramp.color_ramp.elements[1].color = (0.199, 0.199, 0.199, 1.0)
        mix = net.nodes.new("ShaderNodeMixRGB")
        mix.inputs[2].default_value = (0.811, 0.889, 0.916, 1.0)
        coordinates = uv.outputs["Object"]
        if name == BOUND:
            # Preserve the yarn registration when the cloth gathers.
            attr = net.nodes.new("ShaderNodeAttribute")
            attr.attribute_name = "warp"
            coordinates = attr.outputs["Vector"]
            for node in net.nodes:
                if node.type == "TEX_COORD":
                    for link in list(node.outputs["Object"].links):
                        net.links.new(coordinates, link.to_socket)
        net.links.new(coordinates, wave.inputs[0])
        net.links.new(wave.outputs[0], ramp.inputs[0])
        net.links.new(ramp.outputs[0], mix.inputs[0])
        net.links.new(original, mix.inputs[1])
        net.links.new(mix.outputs[0], bs.inputs["Base Color"])
    paint(SEAM, "adc3cf", 0.71, grain=0.017, scale=0.42, sheen=0.38)
    paint(RIM, "4e708c", 0.71, grain=0.021, scale=0.51, sheen=0.34)
    paint(PEARL, "ede6d5", 0.264, grain=0.013, scale=1.3, coat=0.35)
    paint(STITCH, "f3f0e3", 0.62, grain=0.019, scale=0.21, sheen=0.46)


def patch(root, k, point, nx, ny, thickness, reverse=False):
    # A sewn surface with a real edge. No unconnected planes over the slit.
    v = [point(i / nx, j / ny) for j in range(ny + 1) for i in range(nx + 1)]
    faces = []
    for j in range(ny):
        for i in range(nx):
            a = j * (nx + 1) + i
            quad = (a, a + 1, a + nx + 2, a + nx + 1)
            faces.append(quad[::-1] if reverse else quad)
    obj = mesh(root, k, v, faces, smooth=True)
    edge = obj.modifiers.new("Cotton layers", "SOLIDIFY")
    edge.thickness = thickness * 0.001
    edge.offset = 0.0
    return obj


def stitch(root, coords, n, radius=0.097, k=SEAM):
    # Backstitched line with alternating dips in and out of the fabric.
    pts = []
    for j in range(n):
        for s, z in ((0.0, -0.127), (0.185, 0.035), (0.79, 0.073), (0.93, -0.082)):
            x, y, h = coords((j + s) / n)
            pts.append((x, y, h + z))
    wire(root, k, pts, radius, soft=False)


def button(root, y, z):
    # Four actual holes, underside winding and two pairs of sewn loops.
    p = group(root, "Sewn button", (0.0, y, z))
    holes = [ellipse(2 * cos(a), 2 * sin(a), 1.0, 1.0, 24) for a in np.arange(4) * pi / 2]
    perforate(p, PEARL, (0.0, 0.0, 0.0), ellipse(0.0, 0.0, 5.5, 5.5, 88), holes, 2.0, 0.184)
    for i in range(2):
        s = 1 - 2 * i
        for o in (-0.236, 0.0, 0.236):
            wire(
                p,
                STITCH,
                [
                    (0.0, 0.0, -3.16),
                    (2 * s, o, -1.96),
                    (2 * s, o, 0.83),
                    (1.68 * s, 0.26 * s + o, 1.16),
                    (0.26 * s + o, 1.68 * s, 1.16),
                    (o, 2 * s, 0.83),
                    (o, 2 * s, -1.96),
                    (0.0, 0.0, -3.16),
                ],
                0.14,
            )
    for h in np.linspace(-3.04, -2.19, 6):
        bead(p, STITCH, (0.0, 0.0, h), 0.46, 0.108, n=28)


def buttonhole(facing):
    """One continuous half-panel per side, tapered to the two sewn bar tacks."""
    # A denser grid around the working slit. Outside the slit both long edges
    # return to x=0 and share the original flat centre seam.
    yy = np.r_[
        np.linspace(-37.0, -11.0, 20, endpoint=False),
        np.linspace(-11.0, 11.0, 177),
        np.linspace(11.0, 37.0, 21)[1:],
    ]
    for side in (-1, 1):

        def cloth(u, v):
            y = yy[round(v * (len(yy) - 1))]
            taper = min(1.0, max(0.0, (7.5 - abs(y)) / 1.32))
            return side * (16.0 * u + 0.65 * taper * (1.0 - u)), y, 0.0

        panel = patch(facing, BOUND, cloth, 56, len(yy) - 1, 1.05, side < 0)
        v = np.empty(3 * len(panel.data.vertices), np.float32)
        panel.data.vertices.foreach_get("co", v)
        rest = panel.data.attributes.new(name="warp", type="FLOAT_VECTOR", domain="POINT")
        rest.data.foreach_set("vector", v)
        PANELS[side] = (panel, v.reshape(-1, 3).astype(float) * 1000.0)
        # Overcasting crosses the raw edge, with the same taper at either end.
        thread = []
        for y in np.linspace(-7.04, 7.04, 37):
            for theta in np.arange(12) * pi / 6:
                t = y + 0.366 * theta / (2 * pi)
                taper = min(1.0, max(0.0, (7.5 - abs(t)) / 1.32))
                thread.append(
                    (side * (0.65 * taper + 0.49 + 0.516 * cos(theta)), t, 0.637 * sin(theta))
                )
        # Separate top cord and wrapped thread follow the moving fabric.
        paths = [
            (thread, 0.136, RIM),
            (
                [
                    (side * (0.65 * min(1.0, max(0.0, (7.5 - abs(t)) / 1.32)) + 0.143), t, 0.489)
                    for t in np.linspace(-7.31, 7.31, 65)
                ],
                0.196,
                SEAM,
            ),
        ]
        for path, r, k in paths:
            line = wire(facing, k, path, r, soft=False)
            CORDS[side].append((line, np.array(path)))
        for j in range(4):
            y = side * (7.49 + j * 0.196)
            wire(facing, RIM, [(-1.42, y, 0.498), (0.0, y, 0.64), (1.42, y, 0.498)], 0.121)


def update(poses):
    """Bind the slit to the measured edge poses without reading the scorer."""
    origin, q = poses["facing"]
    inv = Quaternion(q).inverted()
    for side, (panel, v) in PANELS.items():
        point, rot = poses["lip" + str(side)]
        R = inv @ Quaternion(rot)
        outer = inv @ (Vector(point) - Vector(origin)) * 1000.0
        tip = outer + R @ Vector((-side * 6.85, 0.0, 0.0))
        travel = max(0.0, side * outer.x - 7.5)

        def deform(rest):
            x, y, z = rest.T
            along = np.clip((7.5 - np.abs(y)) / 1.62, 0.0, 1.0)
            along = along * along * (3.0 - 2.0 * along)
            u = np.clip((np.abs(x) - 0.65) / 13.84, 0.0, 1.0)
            weight = along * (1.0 - u) ** 1.22
            # Gather the fabric into shallow ripples towards the fixed seam.
            ridge = np.sin(u * 11.4 + 0.27 * y) * np.sin(np.pi * u)
            h = tip.z * (1.0 - u) ** 1.31 + 0.128 * travel * ridge
            return np.column_stack((x + (tip.x - side * 0.65) * weight, y, z + weight * h))

        panel.data.vertices.foreach_set("co", (deform(v) * 0.001).astype(np.float32).ravel())
        panel.data.update()
        for line, xyz in CORDS[side]:
            points = line.data.splines[0].points
            co = np.column_stack((deform(xyz) * 0.001, np.ones(len(xyz))))
            points.foreach_set("co", co.astype(np.float32).ravel())
            line.data.update_tag()


def placket(name, side, width):
    center = frame(name)
    # End sections are children of the same roll along its actual hinge.
    for suffix, a, b in (("/neck", 37.0, 84.0), ("/tail", -146.0, -37.0), ("", -37.0, 37.0)):
        p = frame(name + suffix)
        middle = (a + b) * 0.5
        if side == 1 and not suffix:
            buttonhole(center)
        else:
            slab(p, TAPE, (0.0, middle, 0.0), (width, b - a, 1.05), 0.21, 0.136)
        for s in (-1.0, 1.0):
            x = s * (0.5 * width - 1.46)
            stitch(p, lambda t: (x, a + 1.0 + t * (b - a - 2.0), 0.532), round((b - a) / 2.42))
        # A rounded pressed fold at the free edge.
        wire(
            p,
            BLUE,
            [
                (-side * (width * 0.5 - 0.11), a + 0.08, 0.06),
                (-side * (width * 0.5 - 0.11), b - 0.08, 0.06),
            ],
            0.352,
        )
        if suffix == "/tail":
            if side < 0:
                button(p, -84.0, 3.725)
            else:
                for s in (-1, 1):
                    wire(p, RIM, [(0.45 * s, -91.5, 0.535), (0.45 * s, -76.5, 0.535)], 0.334)
                    stitch(p, lambda t: (1.05 * s, -91.0 + 14 * t, 0.56), 14, 0.135)
    if side < 0:
        button(frame("button"), 0.0, 3.2)


def panel(side, name, width):
    p = frame(name + "/panel")
    hinge = 35.0 + width * 0.5

    def outer(u, v):
        y = -146.0 + v * 307.0
        x = hinge + (135.0 - hinge) * u
        # Folds reflect across the placket, with small differences between sides.
        t = (y - 84.0) / 77.0
        if t > 0.0:
            x += max(0.0, (73.0 - hinge) * (1.0 - u) * min(1.0, t * 2.12))
            y -= t * t * u * u * 13.0
        h = sin(pi * u)
        rim = 1.32 * exp(-(((u - 0.91) / 0.051) ** 2))
        z = 0.14 + h * (
            1.9 + 1.31 * cos(y * 0.071 + u * 4.0 + side) + 0.46 * cos(y * 0.124 - u * 7.5)
        )
        z += rim + 0.46 * (1 + sin(0.059 * y + u * 7)) * h
        z += 0.48 * sin(y * 0.27 + u * 11) * sin(pi * u) ** 2
        z += 5.67 * exp(-(((v - 0.143 - 0.43 * u) / 0.051) ** 2)) * h
        z += 4.22 * exp(-(((v - 0.65 - 0.177 * u) / 0.031) ** 2)) * h
        z += 1.58 * u**6 * (1.0 + cos(y * 0.074)) + 0.92 * sin(y * 0.218 + 7 * u + side) * h
        return (
            side * (x + 1.15 * sin(y * 0.105) * u**6),
            y + 2.17 * sin(pi * u) * cos(u * 8.0) * (1 - v) ** 6,
            z,
        )

    patch(p, BLUE, outer, 44, 96, 0.89, side < 0)
    for j in (0, 1):
        stitch(p, lambda t: tuple(np.add(outer(0.947 - j * 0.04, t), (0, 0, 0.46))), 105)
    stitch(p, lambda t: tuple(np.add(outer(t, 0.014), (0, 0, 0.49))), 32)
    roll = frame(name + "/roll")

    def inner(u, v):
        y = -146.0 + 230.0 * v
        return (
            side * (width / 2 + 35.0 * u),
            y,
            0.033
            + sin(pi * u)
            * (0.734 + 0.32 * cos(y * 0.213 + u * 1.96) + 0.33 * cos(y * 0.074 + side * u * 2.8)),
        )

    patch(roll, BLUE, inner, 16, 70, 0.964, side < 0)
    stitch(roll, lambda t: tuple(np.add(inner(0.074, t), (0, 0, 0.51))), 79)
    placket(name, side, width)


def collar(shirt):
    # Open, curved stand, a turned collar and two pointed leaves. Nominal
    # stand height 32 mm, flat fold width 39.55 mm, back rise from the roll.
    def stand(u, v):
        a = -pi / 2 + 0.148 + u * (2 * pi - 0.296)
        return (
            (72.0 - 4.1 * v) * cos(a),
            138.0 + (61.0 - 3.4 * v) * sin(a),
            6.6 + 32.0 * v + 1.54 * cos(2 * a),
        )

    patch(shirt, NAVY, stand, 101, 11, 2.1)
    for v in (0.091, 0.92):
        stitch(shirt, lambda t: stand(t, v), 139, 0.153)
    # Rear of the folded yoke is rounded under the turned collar.
    slab(shirt, NAVY, (0.0, 148.0, 2.26), (180.0, 126.0, 4.44), 48.0, 1.86)

    def neck(u, v):
        a = -pi / 2 + 0.21 + u * (2 * pi - 0.42)
        flare = 26.6 * v**1.34
        return (
            (69.0 + flare) * cos(a),
            138.0 + (58.0 + flare) * sin(a),
            38.62 - 29.0 * v**1.41 + v * 2.1 * sin(2 * a) + cos(2 * a) + 2.4 * sin(pi * v),
        )

    patch(shirt, BLUE, neck, 120, 18, 1.17, True)
    stitch(shirt, lambda u: tuple(np.add(neck(u, 0.914), (0.0, 0.0, 0.94))), 194)
    for side in (-1, 1):

        def lapel(u, v):
            # A gentle convex fold from the neck to the pointed end.
            xa = 15.0 + u * 55.0
            ya = 81.0 + 53.0 * u**1.85
            za = 37.6 + 1.61 * sin(u * 6.0)
            xb = 32.0 + 62.0 * u**0.94
            yb = 34.0 + 94.0 * u**1.47
            zb = 7.31 + 4.0 * u
            return (
                side * (xa + (xb - xa) * v),
                ya + (yb - ya) * v,
                za + (zb - za) * v + sin(v * pi) * (2.57 + 1.38 * sin(u * pi)),
            )

        patch(shirt, BLUE, lapel, 24, 20, 1.34, side > 0)
        for coords, count in ((lambda u: lapel(u, 0.947), 39), (lambda u: lapel(0.048, u), 19)):
            stitch(shirt, lambda t: tuple(np.add(coords(t), (0.0, 0.0, 0.73))), count, 0.115)
    # The small woven size tab lies inside the back of the collar.
    label = group(shirt, "Neck label", (0.0, 191.74, 23.0), (90.0, 0.0, 0.0))
    slab(label, STITCH, (0.0, 0.0, 0.0), (40.0, 13.84, 0.42), 0.82, 0.17)
    typeface(label, "C O T T O N", NAVY, (0.0, 2.19, 0.263), 4.14, weight=0.064)
    typeface(label, "40    /    M", NAVY, (0.0, -2.97, 0.27), 3.01)


def build():
    PANELS.clear()
    for lines in CORDS.values():
        lines.clear()
    materials()
    shirt = frame("shirt")
    # Three softly rounded, pressed layers of the folded back.
    for i in range(3):
        slab(
            shirt,
            (NAVY, BLUE, NAVY)[i],
            (0.0, 16.0 + i * 0.86, 0.74 + i * 1.37),
            (270.0 - i * 0.76, 348.0 - i * 1.12, 1.48),
            12.8,
            0.644,
        )
    for s in (-1.0, 1.0):
        wire(
            shirt,
            NAVY,
            [
                (s * 129.0, -150.0, 2.4),
                (s * 134.0, -130.0, 2.4),
                (s * 135.0, 14.0, 2.4),
                (s * 134.0, 157.0, 2.4),
                (s * 128.0, 181.0, 2.4),
            ],
            1.76,
        )
    collar(shirt)
    panel(-1, "band", 20.0)
    panel(1, "facing", 32.0)
