"""Pen body and ink stick, from the open triangular pen interface in refill.py."""

from math import cos, pi, sin, sqrt

from artkit import bead, disc, frame, lathe, mesh, paint, relief, tube

AX = (0, 90, 0)


def barrel():
    root = frame("barrel")
    # The intersection of an equilateral prism and a cone. Keep both bores
    # completely open and use one continuous shell around the stepped seat.
    v, faces = [], []
    n = 240
    taper = (20.0 - 2.35) / 20.0
    for i in range(n):
        t = i * 2 * pi / n - pi / 6
        y, z = cos(t), sin(t)
        r = 12 / sqrt(12) / max(-z, (z + sqrt(3) * y) / 2, (z - sqrt(3) * y) / 2)
        x = 50.0 - (r - 2.35) / taper
        profile = [
            (-50, 1.89),
            (-50, r - 0.12),
            (-49.91, r),
            (x - 0.13, r),
            (x + 0.05, r - 0.05),
            (49.84, 2.35 + taper * 0.16),
            (49.84, 2.35),
            (40.08, 2.35),
            (40, 2.29),
            (40, 1.85),
            (-49.96, 1.85),
        ]
        v.extend((u, a * y, a * z) for u, a in profile)
    count = len(profile)
    for i in range(n):
        a = i * count
        b = ((i + 1) % n) * count
        for j in range(count):
            k = (j + 1) % count
            faces.append((a + j, b + j, b + k, a + k))
    mesh(root, "pen resin", v, faces, smooth=32.0)


def build(spent=False):
    plastic = paint("pen resin", "21588c", 0.418, grain=0.017, scale=0.207, coat=0.19)
    # Very fine fused-filament strata perpendicular to the pen's length.
    n = plastic.node_tree
    coords = n.nodes.new("ShaderNodeTexCoord")
    pattern = n.nodes.new("ShaderNodeTexWave")
    pattern.bands_direction = "X"
    pattern.inputs["Scale"].default_value = 11800.0
    n.links.new(coords.outputs["Object"], pattern.inputs["Vector"])
    bump = n.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.29
    bump.inputs["Distance"].default_value = 0.000019
    n.links.new(pattern.outputs[0], bump.inputs["Height"])
    n.links.new(n.nodes.get("Bump").outputs[0], bump.inputs["Normal"])
    n.links.new(bump.outputs[0], n.nodes.get("Principled BSDF").inputs["Normal"])
    paint("pen ink", "14234d", 0.21, coat=0.52)
    paint("pen ferrule", "202129", 0.28, coat=0.25, grain=0.013, scale=0.077)
    paint("pen tip", "bc9250", 0.26, 0.91, grain=0.003, scale=0.118)
    paint("pen ball", "999a98", 0.17, 0.87)
    clear = paint("pen tube", "d7e2e2", 0.15, ior=1.48, coat=0.21, glass=0.69)
    net = clear.node_tree
    t = net.nodes.new("ShaderNodeBsdfTransparent")
    mix = net.nodes.new("ShaderNodeMixShader")
    mix.inputs[0].default_value = 0.715
    net.links.new(net.nodes.get("Principled BSDF").outputs[0], mix.inputs[1])
    net.links.new(t.outputs[0], mix.inputs[2])
    net.links.new(mix.outputs[0], net.nodes.get("Material Output").inputs["Surface"])
    barrel()
    stick("cartridge", 104.0)
    if spent:
        stick("spent", 4.0)


def stick(name, fill):
    r = frame(name)
    tube(r, "pen tube", (-5, 0, 0), 1.015, 1.5, 121.0, 0.044, AX)
    disc(r, "pen ink", (55.5 - fill / 2, 0, 0), 1.008, fill, 0.37, AX)
    bead(r, "pen ink", (55.53 - fill, 0, 0), 0.835, 0.174, AX)
    lathe(
        r,
        "pen ferrule",
        (0, 0, 0),
        [
            (0.91, 54.89),
            (1.47, 54.91),
            (1.47, 55.5),
            (1.91, 55.5),
            (2.0, 55.68),
            (2.0, 64.92),
            (1.94, 65.35),
            (1.8, 65.5),
            (0.91, 65.5),
        ],
        0.028,
        AX,
    )
    lathe(
        r,
        "pen tip",
        (0, 0, 0),
        [
            (0.37, 65.48),
            (1.15, 65.48),
            (1.15, 68.91),
            (1.12, 69.1),
            (0.61, 71.03),
            (0.512, 71.19),
            (0.419, 71.256),
            (0.37, 71.25),
        ],
        0.018,
        AX,
    )
    for x in (65.76, 65.95, 66.12):
        bead(r, "pen tip", (x, 0, 0), 1.145, 0.024, AX)
    relief(r, "pen ball", (71, 0, 0), (0.5, 0.5, 0.5))
