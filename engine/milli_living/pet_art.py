"""Empty, thin-walled PET, the measured closure and a blue polypropylene cap."""

from math import cos, pi, radians, sin
from pathlib import Path

import numpy as np
from artkit import (
    bead,
    disc,
    frame,
    group,
    lathe,
    mesh,
    paint,
    slab,
    tube,
    typeface,
    wire,
)


def clear():
    # Thin translucent polymer. Keep grazing reflections over a transparent
    # background without making several nested walls read like solid glass.
    material = paint(
        "bottle PET", "e7f4f7", 0.079, coat=0.18, grain=0.003, scale=0.67, ior=1.56, glass=0.887
    )
    nodes = material.node_tree.nodes
    link = material.node_tree.links.new
    surface = nodes.get("Principled BSDF")
    transparent = nodes.new("ShaderNodeBsdfTransparent")
    transparent.inputs[0].default_value = (0.969, 0.988, 0.997, 1.0)
    fresnel = nodes.new("ShaderNodeFresnel")
    fresnel.inputs[0].default_value = 1.57
    math = nodes.new("ShaderNodeMath")
    math.operation = "ADD"
    math.inputs[1].default_value = 0.433
    link(fresnel.outputs[0], math.inputs[0])
    blend = nodes.new("ShaderNodeMixShader")
    link(math.outputs[0], blend.inputs[0])
    link(transparent.outputs[0], blend.inputs[1])
    link(surface.outputs[0], blend.inputs[2])
    link(blend.outputs[0], nodes.get("Material Output").inputs["Surface"])


def bottle(p):
    # Both walls, five moulded feet and two shallow grooves are indexed
    # directly from the CC0 mesh. Join at the 178 mm shoulder ring.
    with np.load(
        Path(__file__).with_name("bottle_assets") / "shell.npz", allow_pickle=False
    ) as data:
        mesh(p, "bottle PET", data["v"], data["f"], smooth=48.0)
    lathe(
        p,
        "bottle PET",
        (0, 0, 0),
        [
            (10.9, -25.05),
            (12.5, -25.05),
            (12.5, -18.31),
            (12.88, -17.69),
            (16.3, -17.0),
            (16.5, -16.73),
            (16.5, -15.72),
            (16.14, -15.39),
            (12.25, -15.39),
            (12.25, -11.2),
            (14.0, -10.8),
            (14.0, -9.8),
            (12.10, -9.8),
            (12.10, -1.7),
            (12.535, -1.4),
            (12.535, -0.2),
            (12.25, 0.0),
            (11.15, 0.0),
            (10.87, -0.19),
        ],
        0.043,
    )
    thread(p, False)
    label = group(p, "Sleeve label", (0, 0, -122.0))
    tube(label, "aqua ink", (0, 0, 0), 31.697, 32.15, 57.0, 0.02, n=168)
    for z, width, k in (
        (27.6, 1.8, "ink deep"),
        (26.28, 0.54, "film white"),
        (-27.6, 1.8, "ink deep"),
        (-25.57, 0.83, "ink deep"),
        (-1.8, 0.4, "film white"),
    ):
        tube(label, k, (0, 0, z), 32.144, 32.4, width, n=168)
    for j in range(4):
        a = j * pi / 2
        for line, z, h, k in [
            ("S P R I N G", 11.0, 5.31, "ink deep"),
            ("W A T E R", 4.4, 3.76, "ink deep"),
            ("500 mL", -21.0, 4.2, "ink deep"),
        ]:
            for i, ch in enumerate(line):
                if ch == " ":
                    continue
                t = a + (i - (len(line) - 1) / 2.0) * h * 0.456 / 32.0
                typeface(
                    label,
                    ch,
                    k,
                    (32.19 * cos(t), 32.19 * sin(t), z),
                    h,
                    (90, 0, np.degrees(t) + 90),
                    weight=0.057,
                )
        for w in range(3):
            line = []
            for t in np.linspace(-0.51, 0.51, 32):
                z = -9.0 - 2.37 * w + 1.32 * sin(10.0 * t + 0.27 * w)
                line.append((32.21 * cos(t + a), 32.21 * sin(t + a), z))
            wire(label, "film white", line, 0.29, soft=False, segments=2)


def thread(p, internal):
    k = "bottle cap" if internal else "bottle PET"
    r = 13.35 if internal else 12.98
    pts = []
    for t in np.linspace(0.0, 650.0, 353):
        phase = t % 360.0
        if not internal and min(abs(phase - v) for v in (62.0, 118.0, 242.0, 298.0)) < 4.3:
            if len(pts) > 1:
                wire(p, k, pts, 0.709, soft=False, segments=3)
            pts = []
            continue
        a = radians(-t)
        pts.append((r * cos(a), r * sin(a), -1.7 - 2.70 * (t / 360.0 + (0.5 if internal else 0.0))))
    if len(pts) > 1:
        wire(p, k, pts, 0.63 if internal else 0.709, soft=False, segments=3)


def cap(p):
    # Open underside, single-start internal rib, mould gate and fine grip flutes.
    lathe(
        p,
        "bottle cap",
        (0, 0, 0),
        [
            (13.8, -9.4),
            (15.32, -9.4),
            (15.6, -9.13),
            (15.6, 0.75),
            (15.49, 1.37),
            (14.91, 1.94),
            (14.49, 2.0),
            (0.0, 2.0),
            (0.0, 0.0),
            (13.8, 0.0),
        ],
        0.05,
    )
    for i in range(96):
        a = 2 * pi * i / 96
        slab(
            p,
            "bottle cap",
            (15.61 * cos(a), 15.61 * sin(a), -4.18),
            (0.36, 0.38, 8.83),
            0.127,
            0.064,
            (0, 0, i * 3.75),
            n=3,
        )
    bead(p, "bottle cap", (0, 0, 1.965), 12.92, 0.12)
    disc(p, "bottle cap", (0, 0, 2.0), 0.82, 0.071, 0.032)
    thread(p, True)


def build():
    clear()
    paint("bottle cap", "16599b", 0.39, grain=0.06, scale=0.104, coat=0.099)
    paint("aqua ink", "8aafca", 0.31, grain=0.009, scale=0.16, coat=0.26)
    paint("film white", "edf5f7", 0.29)
    paint("ink deep", "11365c", 0.33)
    bottle(frame("bottle"))
    cap(frame("cap"))
