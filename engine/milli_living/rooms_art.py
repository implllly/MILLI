"""Residential backgrounds beyond the everyday contact surface. Units mm.

The counters share the exact Z=0 datum of the free objects. Only permanent
room features and distant furnishings appear beyond the reachable tabletop.
"""

from math import radians

import bpy
import numpy as np
from artkit import (
    DIR,
    SCENE,
    bead,
    book,
    disc,
    group,
    lathe,
    mat,
    mesh,
    paint,
    put,
    slab,
    wire,
)
from interior import area
from mathutils import Vector


def daylight(seed, side, kitchen):
    rng = np.random.default_rng(seed)
    w = bpy.data.worlds.new("Overcast exterior")
    SCENE.world = w
    w.use_nodes = True
    net = w.node_tree
    env = net.nodes.new("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(str(DIR / "maps" / "studio_small_09_1k.hdr"))
    bg = net.nodes.get("Background")
    net.links.new(env.outputs[0], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 0.265
    target = (390, 0, 42)
    # A large side window supplies grazing reflections. One broad warm bounce
    # near the viewer keeps recessed dark features legible at the native pose.
    area("Sky", (363, 823 * side, 684), target, 21.1, 804.0, 955.0, (0.79, 0.89, 1.0))
    area("Bounce", (-361, -144 * side, 506), target, 11.4, 590.0, 615.0, (1.0, 0.898, 0.788))
    area("Window return", (765, 227 * side, 803), target, 5.1, 634.0, 338.0, (1.0, 0.968, 0.891))
    area(
        "Back wall", (-120, -331 * side, 634), (973, 0, 257), 9.8, 695.0, 680.0, (1.0, 0.897, 0.822)
    )
    tilt = rng.uniform(0.615, 0.972)
    direction = Vector((-rng.uniform(0.26, 0.49), -side, -tilt))
    sun = bpy.data.lights.new("Late morning", "SUN")
    sun.energy = rng.uniform(1.4, 2.5) if kitchen else rng.uniform(1.03, 1.86)
    sun.color = (1.0, 0.836, 0.648)
    sun.angle = radians(rng.uniform(3.0, 5.0))
    light = put(bpy.data.objects.new("Late morning", sun), None)
    light.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    # Real mullions cast broken angled shadows from outside the work zone.
    span = 831.0
    for j in range(-3, 5):
        slab(None, "enamel", (157.0 + 351 * j, side * span, 549), (32.0, 65.0, 1750.0), 2.6, 0.94)
    for z in (-105.0, 557.0, 1198.0):
        slab(None, "enamel", (390.0, side * span, z), (2520.0, 65.0, 34.0), 2.1, 1.1)
    slab(None, "oak", (340.0, side * span, -137.0), (2450.0, 265.0, 32.0), 5.0, 2.0)
    slab(None, "plaster", (425.0, -side * 1160, 65.0), (3160.0, 145.0, 2710.0))
    slab(None, "room", (400.0, 0.0, 2260.0), (4400.0, 3500.0, 120.0))
    slab(None, "oak", (300.0, 0.0, -765.0), (4800.0, 4700.0, 65.0), 4.0, 1.0)


def wall_shelf(rng, side=1):
    for name, col in (
        ("cloth teal", "385253"),
        ("cloth navy", "243040"),
        ("cloth clay", "974e33"),
        ("cloth wheat", "b5a58a"),
        ("cloth ochre", "b29347"),
    ):
        paint(name, col, 0.66, grain=0.049, scale=1.4, sheen=0.16)
    # A mounted wall shelf. The only shelf is behind the back of the table.
    slab(None, "plaster", (1188.0, 0.0, 310.0), (80.0, 2840.0, 2640.0))
    slab(None, "oak", (1015.0, 0.0, 82.0), (264.0, 1650.0, 27.0), 4.0, 1.6)
    slab(None, "oak", (1015.0, 0.0, 442.0), (264.0, 1650.0, 24.0), 4.0, 1.6)
    for y in (-755.0, -111.0, 627.0):
        slab(None, "oak", (1015.0, side * y, 260.0), (264.0, 24.0, 350.0), 2.0, 1.0)
    for a, (x, y, w, h, title, col) in enumerate(
        [
            (1025.0, -381.0, 245.0, 26.0, "THE GARDEN", "cloth teal"),
            (1029.0, -381.0, 214.0, 18.0, "PHOTOGRAPHS", "cloth wheat"),
            (1030.0, -381.0, 225.0, 26.0, "MATERIALS", "cloth clay"),
        ]
    ):
        book(
            None,
            (x, side * y, [108.5, 130.5, 152.5][a]),
            (190.0, w, h),
            title,
            col,
            angle=rng.uniform(-5, 5),
            thickness=2.3,
        )
    y = 151.0
    for i, col in enumerate(["navy", "wheat", "teal", "ochre", "clay", "wheat", "navy"]):
        width = rng.uniform(16.0, 37.0)
        h = rng.uniform(188.0, 298.0)
        block = group(None, "Book", (1025.0, side * (y + 0.5 * width), 95.5 + h / 2), (90.0, 0, 0))
        book(
            block,
            (0.0, 0.0, 0.0),
            (rng.uniform(147.0, 193.0), h, width),
            ["JOURNAL", "LANDSCAPE", "VOLUME 2", "ATLAS", "HOME", "GROW", "STUDIO"][i],
            "cloth " + col,
            0,
            thickness=1.4,
        )
        y += width + 0.86
    for y, r, h in ((30.0, 39.0, 114.0), (-41.0, 28.0, 76.0)):
        lathe(
            None,
            "ceramic",
            (985.0, side * y, 95.5),
            [
                (0, 0),
                (0.78 * r, 0),
                (0.9 * r, 4),
                (r, 0.3 * h),
                (0.98 * r, 0.51 * h),
                (0.86 * r, 0.62 * h),
                (0.49 * r, 0.71 * h),
                (0.37 * r, 0.76 * h),
                (0.36 * r, h - 1),
                (0.33 * r, h),
                (0.25 * r, h),
                (0.27 * r, h - 7),
                (0.2 * r, 8),
                (0, 7),
            ],
            0.5,
        )


def backsplash(rng):
    """Wall-mounted fittings beyond the counter. Nothing rests on the worktop."""
    side = int(rng.choice((-1, 1)))
    metal = "brushed kitchen rail"
    paint(metal, "ada698", 0.27, 0.87, anisotropy=0.52, grain=0.023, scale=0.18)
    for name, color in [("tea towel", "e1d8c1"), ("selvedge", "5c716e")]:
        paint(
            name,
            color,
            0.81,
            sheen=0.36,
            texture="fabric_pattern_07",
            tint=True,
            grain=0.128,
            scale=142.0,
        )
    # A dark green selvedge on a dish towel looped over a metal rod.
    y0 = side * float(rng.uniform(318.0, 404.0))
    disc(None, metal, (819.0, y0, 353.0), 7.5, 426.0, 0.95, (90, 0, 0))
    for d in (-196.0, 196.0):
        disc(None, metal, (867.0, y0 + d, 353.0), 18.0, 11.0, 1.5, (0, 90, 0))
        disc(None, metal, (840.0, y0 + d, 353.0), 7.0, 55.0, 0.5, (0, 90, 0))
    mid = y0 + rng.uniform(-42.0, 42.0)

    def folded(u, v):
        # Warp goes over the bar and down on both faces.
        x = 819.0 + 10.1 * np.sin(v)
        y = mid + u * 91.0
        z = 353.0 + 10.1 * np.cos(v)
        return x, y, z

    def edge(u, t, sign):
        bend = np.sin(7.4 * u - 1.8 * t) + 0.43 * np.sin(14.0 * u + 0.26 * t)
        x = 819.0 + sign * (10.1 + 10.8 * t + 10.2 * bend * t - 2.1 * t * t * np.cos(7.1 * t + u))
        y = mid + u * (91.0 + t * 9.0) + 8.0 * np.sin(1.4 * t + 3.0 * u) * t
        z = 353.0 - t * (
            (211.0 if sign > 0 else 256.0) + 5.6 * np.sin(2.4 * u) + 3.0 * np.cos(5.3 * u)
        )
        return x, y, z

    coords = np.linspace(-1.0, 1.0, 85)
    rows = [[edge(u, t, 1.0) for u in coords] for t in np.linspace(1.0, 0.0, 61)[:-1]]
    rows.extend([[folded(u, v) for u in coords] for v in np.linspace(np.pi / 2, -np.pi / 2, 16)])
    rows.extend([[edge(u, t, -1.0) for u in coords] for t in np.linspace(0.0, 1.0, 95)[1:]])
    faces = []
    stripes = []
    n = len(coords)
    for j in range(len(rows) - 1):
        for i in range(n - 1):
            a = j * n + i
            faces.append((a, a + 1, a + n + 1, a + n))
            stripes.append(int(len(rows) - j in (8, 10, 11, 15) or i in (2, n - 4)))
    cloth = mesh(None, "tea towel", np.array(rows).reshape(-1, 3), faces, smooth=True)
    cloth.data.materials.append(mat("selvedge"))
    cloth.data.polygons.foreach_set("material_index", np.asarray(stripes, np.int32))
    cloth.modifiers.new("Turned hem", "SOLIDIFY").thickness = 0.0014
    wire(None, "tea towel", rows[-1], 1.8, soft=False)
    for i in (0, -1):
        wire(None, "tea towel", [row[i] for row in rows], 1.45, soft=False)

    # Porcelain canisters on a narrow wall rack, hanging clear of the work area.
    y = -side * float(rng.uniform(310.0, 421.0))
    slab(None, "oak", (832.0, y, 169.0), (76.0, 348.0, 15.0), 2.6, 1.2)
    for d in (-156.0, 156.0):
        slab(None, metal, (865.0, y + d, 197.0), (5.0, 9.0, 126.0), 2.0, 0.9)
        wire(
            None,
            metal,
            [
                (864.0, y + d, 252.0),
                (795.0, y + d, 177.0),
                (795.0, y + d, 162.0),
                (863.0, y + d, 158.0),
            ],
            2.6,
            soft=False,
        )
    for i, shade in enumerate(("ceramic", "porcelain", "ceramic")):
        h = rng.uniform(83.0, 125.0)
        p = group(None, "Pantry ceramic", (832.0, y + 79.0 * (i - 1), 176.5))
        lathe(
            p,
            shade,
            (0.0, 0.0, 0.0),
            [
                (0.0, 0.0),
                (26.0, 0.0),
                (31.0, 1.0),
                (32.0, 5.0),
                (32.0, h - 14.0),
                (31.8, h - 11.0),
                (28.0, h - 5.0),
                (27.0, h),
                (0.0, h),
            ],
            0.45,
        )
        disc(p, "oak", (0.0, 0.0, h + 4.0), 29.0, 9.0, 1.2)
        disc(p, "oak", (0.0, 0.0, h + 10.0), 11.0, 6.0, 1.2)
        bead(p, metal, (0.0, 0.0, h - 2.0), 27.8, 0.73)


def kitchen(rng):
    # Warm, speckled quartz and individual satin subway tiles.
    from balcony_art import _porcelain

    material = _porcelain()
    bs = material.node_tree.nodes.get("Principled BSDF")
    bs.inputs["Coat Weight"].default_value = 0.29
    bs.inputs["Coat Roughness"].default_value = 0.221
    for i, col in enumerate(("688078", "596e68", "687f78", "657971", "62776e")):
        paint("tile" + str(i), col, 0.32, grain=0.013, scale=5.8, coat=0.37)
    paint("grout", "cac3b5", 0.79, grain=0.14, scale=0.74)
    slab(None, "grout", (898.0, 0.0, 240.0), (42.0, 2540.0, 2370.0))
    for j in range(9):
        for i in range(-5, 6):
            y = i * 197.0 + (j % 2) * 98.5
            slab(
                None,
                "tile" + str(rng.integers(5)),
                (874.5 + rng.normal(0.0, 0.42), y, j * 94.0 + 46.5),
                (7.8, 194.7, 91.6),
                1.3,
                1.46,
            )
    slab(None, "balcony/stone", (348.0, 0.0, -17.0), (1046.0, 1260.0, 34.0), 8.0, 2.0)
    slab(None, "balcony/stone", (854.0, 0.0, 26.0), (32.0, 1260.0, 52.0), 2.0, 1.8)
    # Shaker cabinetry above counter height.
    for j in range(-3, 4):
        y = 406 * j
        slab(None, "enamel", (756.0, y, 767.0), (244.0, 403.0, 607.0), 1.8, 1.1)
        slab(None, "porcelain", (628.0, y, 767.0), (13.0, 403.0, 606.0), 1.8, 1.1)
        slab(None, "enamel", (620.0, y, 767.0), (7.0, 324.0, 549.0), 1.8, 1.1)
    backsplash(rng)
    area("Cabinet strip", (684, 0, 454), (798, 0, 103), 2.5, 976.0, 68.0, (1.0, 0.843, 0.611))


def lounge(rng, side):
    paint(
        "linen sofa",
        "718279",
        0.77,
        texture="fabric_pattern_07",
        tint=True,
        grain=0.073,
        scale=249.0,
        sheen=0.39,
    )
    paint("linen seam", "a4ad9d", 0.79, sheen=0.21)
    paint(
        "rug",
        "b2a38f",
        0.77,
        texture="fabric_pattern_07",
        tint=True,
        grain=0.145,
        scale=307.0,
        sheen=0.26,
    )
    slab(None, "plaster", (2210.0, 0.0, 580.0), (101.0, 3120.0, 2610.0))
    slab(None, "rug", (817.0, 0.0, -427.0), (3100.0, 2370.0, 17.0), 22.0, 4.0)
    slab(None, "linen sofa", (1466.0, 0.0, -215.0), (797.0, 2100.0, 245.0), 86.0, 58.0)
    for j in (-1, 0, 1):
        y = 668.0 * j + 89.0 * side
        slab(None, "linen sofa", (1403.0, y, -55.0), (672.0, 663.0, 188.0), 69.0, 46.0)
        slab(None, "linen sofa", (1685.0, y, 112.0), (203.0, 661.0, 473.0), 66.0, 72.0, (0, 11, 0))
        for z in (14.0, -123.0):
            wire(
                None,
                "linen seam",
                [(1067.0, y - 262, z), (1066.0, y, z + 1.6), (1067.0, y + 262, z)],
                1.64,
            )
    for x, y, z, k in ((1453.0, -415.0, 189.0, "oat"), (1410.0, -569.0, 172.0, "den")):
        slab(None, k, (x, side * y, z), (125.0, 377.0, 373.0), 59.0, 56.0, (17.0, -18.0, 8.0))
    slab(None, "smoke wood", (348.0, 0.0, -17.0), (1046.0, 1260.0, 34.0), 24.0, 4.6)


def dressing_room(rng, side):
    """A folding table in front of a linen cupboard, clear of the garment."""
    paint("chalk lacquer", "dbd5cb", 0.43, grain=0.019, scale=1.78, coat=0.083)
    paint("warm handle", "a48558", 0.355, 0.81, grain=0.026, scale=0.23)
    for k, col in enumerate(("8f9485", "b5896d", "d4cbbb", "687280")):
        paint(
            "linen " + str(k),
            col,
            0.82,
            grain=0.134,
            scale=128.0,
            texture="fabric_pattern_07",
            tint=True,
            sheen=0.32,
        )
    slab(None, "oak", (348.0, 0.0, -16.0), (1046.0, 1260.0, 32.0), 14.0, 3.0)
    slab(None, "plaster", (1588.0, 0.0, 325.0), (115.0, 3200.0, 2860.0))
    slab(None, "oak", (1483.0, 0.0, 318.0), (21.0, 2190.0, 2470.0))
    for y in (-738.0, -319.0, 319.0, 738.0):
        slab(None, "chalk lacquer", (1282.0, y, 362.0), (382.0, 20.0, 2206.0), 2.0, 1.0)
    for z in (-287.0, 30.0, 337.0, 664.0):
        slab(None, "oak", (1283.0, 0.0, z), (384.0, 1470.0, 24.0), 3.0, 1.8)
    # A pair of tall painted doors flank an open central linen shelf.
    for sign in (-1, 1):
        y = sign * 532.0
        slab(None, "chalk lacquer", (1084.0, y, 356.0), (20.0, 426.0, 2181.0), 2.0, 1.0)
        for d in (-1, 1):
            slab(
                None, "chalk lacquer", (1072.0, y + 179.0 * d, 357.0), (7.0, 54.0, 2174.0), 1.6, 1.0
            )
        yp = sign * 373.0
        for z in (139.0, 292.0):
            disc(None, "warm handle", (1056.0, yp, z), 6.0, 34.0, 0.5, (0, 90, 0))
        disc(None, "warm handle", (1040.0, yp, 216.0), 5.5, 185.0, 0.8)
    for z in (-138.0, -455.0):
        slab(None, "chalk lacquer", (1084.0, 0.0, z), (19.0, 630.0, 310.0), 3.0, 1.5)
        disc(None, "warm handle", (1059.0, 0.0, z + 83.0), 5.5, 160.0, 0.8, (90, 0, 0))
        for y in (-60, 60):
            disc(None, "warm handle", (1067.0, y, z + 83.0), 4.0, 25.0, 0.6, (0, 90, 0))
    for col, y in enumerate((-143.0, 144.0)):
        z = 42.0
        for i in range(4 - col):
            g = group(
                None,
                "Folded linen",
                (1274.0 + rng.uniform(-17.0, 17.0), side * (y + rng.uniform(-5.0, 5.0)), z),
                (0.0, 0.0, rng.uniform(-3.5, 3.5)),
            )
            shade = "linen " + str((i + col * 2) % 4)
            depth = rng.uniform(284.0, 317.0)
            w = rng.uniform(241.0, 264.0)
            h = rng.uniform(19.0, 27.0)
            for j in range(2):
                slab(g, shade, (j * 2.0, 0.0, h * (j + 0.5)), (depth, w, h), 16.0, h * 0.43)
            wire(
                g,
                shade,
                [
                    (-depth * 0.5, -w * 0.415, h - 0.64),
                    (-depth * 0.5 - 2.0, 0.0, h + 0.55),
                    (-depth * 0.5, w * 0.43, h - 0.66),
                ],
                1.66,
            )
            z += 2 * h - 0.34


def entryway():
    from balcony_art import _porcelain

    _porcelain()
    paint("entry grout", "a9a295", 0.82, grain=0.141, scale=1.84)
    slab(None, "entry grout", (0.0, 0.0, -15.7), (4010.0, 4250.0, 30.0))
    for i in range(-2, 4):
        for j in range(-3, 4):
            slab(
                None,
                "balcony/stone",
                (174.0 + 445.0 * i, 47.0 + 445.0 * j, -7.55),
                (443.2, 443.2, 15.1),
                0.94,
                0.57,
            )
    slab(None, "plaster", (981.0, 0.0, 955.0), (90.0, 3200.0, 2060.0))
    slab(None, "enamel", (923.0, 0.0, 47.0), (32.0, 3200.0, 94.0), 2.7, 1.64)
    slab(None, "enamel", (919.0, 0.0, 94.0), (32.0, 3200.0, 9.0), 2.7, 2.2)
    for s in (-1.0, 1.0):
        slab(None, "enamel", (913.0, s * 724.0, 1041.0), (46.0, 67.0, 2082.0), 3.4, 1.71)


def build(cfg):
    rng = np.random.default_rng(1013 + int(cfg["seed"]))
    side = int(rng.choice((-1, 1)))
    cat = cfg["category"]
    cooking = cat in ("bottle", "zip_bag")
    paint("oak", (0.95, 0.81, 0.646), 0.46, grain=0.028, scale=1282.0, texture="plywood")
    paint(
        "smoke wood",
        (0.616, 0.75, 0.796),
        0.51,
        grain=0.018,
        scale=1722.0,
        texture="wood_table_001",
    )
    paint("plaster", "d6d0c5", 0.83, grain=0.063, scale=2.41)
    daylight(cfg["seed"], side, cooking)
    if cat == "door_key":
        entryway()
        return
    if cooking:
        kitchen(rng)
    elif cat == "shirt":
        dressing_room(rng, side)
    elif cat in ("remote", "ear_tip"):
        lounge(rng, side)
    else:
        wall_shelf(rng, side)
        surface = "smoke wood" if cat == "lockbox" else "oak"
        slab(None, surface, (348.0, 0.0, -16.0), (1046.0, 1260.0, 32.0), 12.0, 2.5)
    for x in (-54.0, 796.0):
        for y in (-549.0, 549.0):
            slab(None, "oak", (x, y, -371.0), (66.0, 66.0, 701.0), 6.0, 2.0)
