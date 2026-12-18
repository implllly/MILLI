"""Cycles setup for the chest and cupboard. All geometry is supplied by the product kit."""

import os
from pathlib import Path

import bpy
import numpy as np
from artkit import DIR, MATS, SCENE, linear, mesh, paint, slab
from furniture_grain import SCANS, planar, veneer
from interior import area
from mathutils import Matrix

MAPS = Path(os.environ.get("MILLI_FURNITURE_MAPS", DIR / "furniture_assets"))
CASES = ("cabinet", "chest")


def _img(net, stem, suffix, uv):
    tex = net.nodes.new("ShaderNodeTexImage")
    tex.image = bpy.data.images.load(
        str(MAPS / (stem + "_" + suffix + ".jpg")), check_existing=True
    )
    tex.extension = "REPEAT"
    if "diff" not in suffix:
        tex.image.colorspace_settings.name = "Non-Color"
    net.links.new(uv, tex.inputs["Vector"])
    return tex.outputs[0]


def _range(net, signal, lo, hi, start=0.2, end=0.8):
    n = net.nodes.new("ShaderNodeMapRange")
    for i, x in enumerate((start, end, lo, hi), 1):
        n.inputs[i].default_value = x
    net.links.new(signal, n.inputs[0])
    return n.outputs[0]


def _multiply(net, source, tint):
    m = net.nodes.new("ShaderNodeMixRGB")
    m.blend_type = "MULTIPLY"
    m.inputs[0].default_value = 1.0
    m.inputs[2].default_value = (*tint, 1)
    net.links.new(source, m.inputs[1])
    return m.outputs[0]


def _veneers():
    for name, (stem, tint, rough, gain) in SCANS.items():
        mat = MATS["milli/" + name]
        net = mat.node_tree
        N, L = net.nodes, net.links.new
        bs = N["Principled BSDF"]
        uv = N.new("ShaderNodeUVMap")
        uv.uv_map = "Board"
        uv = uv.outputs["UV"]
        base = _img(net, stem, "diff_4k", uv)
        L(_multiply(net, base, tint), bs.inputs["Base Color"])
        dull = _img(net, stem, "rough_2k", uv)
        L(_range(net, dull, rough - 0.092, rough + 0.104, 0.18, 0.83), bs.inputs["Roughness"])
        normal = N.new("ShaderNodeNormalMap")
        normal.uv_map = "Board"
        normal.inputs["Strength"].default_value = gain
        L(_img(net, stem, "nor_gl_2k", uv), normal.inputs["Color"])
        L(normal.outputs[0], bs.inputs["Normal"])
        bs.inputs["Coat Weight"].default_value = 0.216 if "walnut" in name else 0.127
        bs.inputs["Coat Roughness"].default_value = 0.231 if "walnut" in name else 0.332
        if "Anisotropic IOR Level" in bs.inputs:
            bs.inputs["Anisotropic IOR Level"].default_value = 0.145


def _fine_relief(label, color, rough, frequency, depth, grain, tone, metal=0.0):
    mat = paint(label, color, rough, metal)
    net = mat.node_tree
    new, L = net.nodes.new, net.links.new
    bs = net.nodes["Principled BSDF"]
    co = new("ShaderNodeTexCoord").outputs["Object"]

    def noise(rate, detail=5.0, distort=0.2):
        t = new("ShaderNodeTexNoise")
        t.inputs["Scale"].default_value = rate
        t.inputs["Detail"].default_value = detail
        t.inputs["Roughness"].default_value = 0.642
        t.inputs["Distortion"].default_value = distort
        L(co, t.inputs["Vector"])
        return t.outputs["Fac"]

    signal = noise(frequency)
    small = noise(grain, 3, 0.1)
    bias = new("ShaderNodeMixRGB")
    bias.inputs[0].default_value = 0.32
    L(signal, bias.inputs[1])
    L(small, bias.inputs[2])
    factor = _range(net, bias.outputs[0], 1 - tone, 1 + tone, 0.28, 0.72)
    L(_multiply(net, factor, linear(color)), bs.inputs["Base Color"])
    L(_range(net, signal, rough - 0.082, rough + 0.079), bs.inputs["Roughness"])
    bump = new("ShaderNodeBump")
    L(small, bump.inputs["Height"])
    bump.inputs["Strength"].default_value = 0.38
    bump.inputs["Distance"].default_value = depth * 0.001
    L(bump.outputs["Normal"], bs.inputs["Normal"])
    return mat


def _surface():
    # Honed stone with sparse dark pores at sub-mm scale. Reflectance
    # and relief share the same marks. There is no baked-in shadow map.
    desk = _fine_relief("Honed warm limestone", "aea99e", 0.558, 11.0, 0.084, 758.0, 0.248)
    net = desk.node_tree
    new, L = net.nodes.new, net.links.new
    bs = net.nodes["Principled BSDF"]
    vor = new("ShaderNodeTexVoronoi")
    vor.inputs["Scale"].default_value = 385.0
    L(new("ShaderNodeTexCoord").outputs["Object"], vor.inputs["Vector"])
    fleck = _range(net, vor.outputs["Distance"], 0.38, 1, 0.028, 0.135)
    mix = new("ShaderNodeMixRGB")
    mix.blend_type = "MULTIPLY"
    mix.inputs[0].default_value = 0.86
    L(bs.inputs["Base Color"].links[0].from_socket, mix.inputs[1])
    L(fleck, mix.inputs[2])
    L(mix.outputs[0], bs.inputs["Base Color"])
    b = new("ShaderNodeBump")
    L(bs.inputs["Normal"].links[0].from_socket, b.inputs["Normal"])
    L(fleck, b.inputs["Height"])
    b.inputs["Strength"].default_value = 0.36
    b.inputs["Distance"].default_value = 0.000176
    L(b.outputs[0], bs.inputs["Normal"])
    return slab(
        None, "Honed warm limestone", (-49.0, -10, -16.0), (1300.0, 3060.0, 32.0), 4.0, 1.86
    )


def furnish_room(cfg):
    _veneers()
    _materials()
    sc = SCENE
    for obj in sc.objects:
        if obj.type == "LIGHT":
            obj.hide_render = True
    sc.world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.104
    sc.view_settings.exposure = -0.57
    sc.view_settings.look = "AgX - Medium High Contrast"
    sc.camera.data.type = "PERSP"
    sc.camera.data.sensor_fit = "HORIZONTAL"
    sc.camera.data.sensor_width = 36.0
    sc.camera.data.clip_end = 9.0
    desk = _surface()
    _fine_relief("Lime plaster", "858c8b", 0.779, 6.4, 0.362, 1760.0, 0.135)
    _fine_relief("Bone paint", "b8b8ad", 0.432, 10.5, 0.119, 861.0, 0.039)
    _fine_relief("Burnished brass", "b69262", 0.353, 162, 0.0024, 3700, 0.116, metal=0.91)
    slab(None, "Lime plaster", (579, 0, 511), (41, 3500, 2470))
    slab(None, "Lime plaster", (0, -928, 694), (3030, 62, 2857))
    slab(None, "Bone paint", (546, 0, 25), (24, 2506, 51), 1.4, 1.25)
    slab(None, "Bone paint", (542, 0, 53), (35, 2334, 5.7), 2.0, 1.2)
    slab(None, "Bone paint", (542, 0, 58), (32, 2334, 5.2), 1.9, 1.32)
    # Diffuse sky through a tall opening, a warmer narrow source outside
    # that opening, and a broad near-wall return. No camera-facing light.
    area("North sky", (-254, 761, 714), (92, 0, 44), 16.9, 532.0, 903.0, (0.84, 0.925, 1.0))
    area("West window", (-318, 1330, 799), (18, 0, 80), 57.0, 96.0, 112.0, (1.0, 0.894, 0.763))
    area("Wall bounce", (-701, -613, 409), (69, 0, 83), 4.2, 648.0, 867.0, (0.798, 0.875, 1.0))
    area("Door return", (151, -549, 697), (84, 0, 126), 2.13, 204.0, 615.0, (0.96, 0.983, 1.0))
    for x in [-683, 49, 662]:
        slab(
            None, "Bone paint", (x, 701, 591), (36.0, 66.0, 1850.0), 1.4, 0.83
        ).visible_camera = False
    for z in (-101, 624, 1380):
        slab(None, "Bone paint", (62, 701, z), (1760, 66, 46.0), 1.75, 0.87).visible_camera = False
    slab(None, "Bone paint", (114, 676, -47), (1560, 251, 31), 3.2, 1.65)
    living_room()
    _outside()
    return desk


def material_mesh(title, material, vertices, faces, smooth):
    tag = "milli/" + material
    if material == "hinge_brass":
        tag = "Burnished brass"
    if material == "oat_suede":
        tag = "Chamois lining"
    if material == "celadon":
        tag = "Copper glaze"
    if material == "rice_glaze":
        tag = "Rice glaze"
    obj = mesh(None, tag, vertices, faces, smooth=smooth, name=title)
    if material in SCANS:
        coords = veneer(title, material, vertices, faces)
        layer = obj.data.uv_layers.new(name="Board")
        layer.data.foreach_set("uv", coords.reshape(-1))
        obj.data.update()
    if (
        material in SCANS
        or material in ("oat_suede", "suede_welt", "oat_thread")
        or title.startswith(("catch ", "2100 "))
    ):
        # Keep the flat faces planar even where a long fan shares the
        # tangent vertices of a small fillet.
        flat = planar(vertices, faces)
        obj.data.polygons.foreach_set("use_smooth", np.logical_not(flat))
        obj.data.update()
    return obj


def pose(obj, p, q):
    obj.matrix_world = Matrix.Translation(np.asarray(p) * 0.001) @ Matrix(q).to_4x4()


def living_room():
    """Static room context beyond the product and key workspace, in mm."""
    from artkit import group, lathe

    for mat, col in [
        ("paper", "e1dcc9"),
        ("linen cover", "465850"),
        ("pressed cloth", "b39b75"),
        ("enamel", "d1cbb9"),
        ("ink", "242725"),
    ]:
        _fine_relief(mat, col, 0.637, 22.0, 0.048, 2350.0, 0.127)
    _fine_relief("olivine glaze", "626f5c", 0.272, 52.0, 0.11, 816.0, 0.31)
    # Low books near the far return and a thrown ceramic vase, well outside
    # the swept volume of the opened door. No contact with the workpieces.
    # A jacket, a paper block in signatures and a fabric hinge. Unprinted
    # spines keep the exact same rhythm in every shot of the task.
    _fine_relief("page cuts", "cfc5aa", 0.82, 390.0, 0.021, 1620.0, 0.042)
    for idx, (pos, size, k, angle) in enumerate(
        [
            ((402.0, -431.0, 0.0), (169.0, 249.0, 25.0), "linen cover", -7.4),
            ((408.0, -424.0, 25.0), (154.0, 222.0, 18.0), "pressed cloth", 3.2),
        ]
    ):
        g = group(None, "Notebook", pos, (0.0, 0.0, angle))
        x, y, h = size
        t = 1.64
        for level in (t / 2, h - t / 2):
            slab(g, k, (0.0, 0.0, level), (x, y, t), 1.49, 0.53)
        slab(g, k, (-x / 2 + 1.18, 0.0, h * 0.5), (2.62, y - 0.02, h), 1.26, 1.21)
        slab(g, "paper", (0.0, 0.0, h * 0.5), (x - 6.0, y - 6.0, h - 2 * t), 1.02, 0.41)
        for j in range(1, 9):
            slab(
                g,
                "page cuts",
                (0.0, 0.0, t + (h - 2 * t) * j / 9),
                (x - 5.85, y - 5.86, 0.11),
                0.11,
                0.034,
            )
        for s in (-1, 1):
            for j in (11.7, 14.3):
                slab(
                    g,
                    "Burnished brass",
                    (-x / 2 - 0.15, s * (y / 2 - j), h * 0.5),
                    (0.12, 1.03 if j < 12.0 else 0.48, h - 3.25),
                    0.054,
                    0.028,
                )
        # Bound cloth strip emerging from the fore edge.
        if idx == 0:
            slab(g, "linen cover", (-32.0, y / 2 - 1.0, h * 0.43), (10.44, 20.6, 0.31), 0.48, 0.074)
    lathe(
        None,
        "olivine glaze",
        (353.0, 411.0, 0.0),
        [
            (12.0, 2.0),
            (44.0, 2.0),
            (47.0, 0.0),
            (53.0, 0.0),
            (54.0, 1.9),
            (54.0, 7.0),
            (67.0, 11.0),
            (73.0, 26.0),
            (75.0, 44.0),
            (74.0, 56.0),
            (70.0, 74.0),
            (57.0, 92.0),
            (41.0, 105.0),
            (33.0, 116.0),
            (30.0, 127.0),
            (29.0, 142.0),
            (28.0, 146.0),
            (24.0, 146.0),
            (23.0, 142.0),
            (25.0, 121.0),
            (32.0, 106.0),
            (46.0, 93.0),
            (57.0, 83.0),
            (65.0, 64.0),
            (67.0, 44.0),
            (62.0, 23.0),
            (49.0, 12.0),
            (1.0, 10.0),
            (1.0, 2.0),
        ],
        n=120,
        smooth=52,
    )
    # Soft reflected break-up on the polish and the narrow metal bezels.
    slab(None, "ink", (-1140, 25, 535), (42, 617, 1139), 1.0, 0.4).visible_camera = False
    slab(None, "ink", (85, -718, 566), (285, 32, 1146), 1.0, 0.4).visible_camera = False
    slab(None, "Bone paint", (-1095, 398, 553), (23, 112, 1042), 1.0, 0.4).visible_camera = False


def _materials():
    for label, col in [("Copper glaze", "3f6e65"), ("Rice glaze", "e0d8c2")]:
        glaze = _fine_relief(label, col, 0.191, 95.0, 0.045, 1340.0, 0.274)
        p = glaze.node_tree.nodes["Principled BSDF"]
        p.inputs["Coat Weight"].default_value = 0.34
        p.inputs["Coat Roughness"].default_value = 0.185
    felt = _fine_relief("Chamois lining", "b7a17e", 0.743, 65.0, 0.146, 5200.0, 0.184)
    liner = felt.node_tree.nodes["Principled BSDF"]
    liner.inputs["Sheen Weight"].default_value = 0.442
    liner.inputs["Sheen Roughness"].default_value = 0.523
    # Different metal finishes occupy the same room, so highlights can
    # move across a turned rim independently of its brushed centre.
    for k, c, rough, metal in [
        ("lock_metal", "b9b2a0", 0.295, 0.948),
        ("rim_steel", "c4bcb0", 0.189, 0.968),
        ("nickel", "cec8bb", 0.188, 0.975),
        ("key_steel", "ada699", 0.247, 0.95),
    ]:
        m = MATS["milli/" + k]
        net = m.node_tree
        bs = net.nodes["Principled BSDF"]
        bs.inputs["Base Color"].default_value = (*linear(c), 1.0)
        bs.inputs["Metallic"].default_value = metal
        bs.inputs["Roughness"].default_value = rough
        if not bs.inputs["Roughness"].is_linked:
            noise = net.nodes.new("ShaderNodeTexNoise")
            noise.inputs["Scale"].default_value = 490.0
            noise.inputs["Detail"].default_value = 5.0
            net.links.new(
                net.nodes.new("ShaderNodeTexCoord").outputs["Object"], noise.inputs["Vector"]
            )
            net.links.new(
                _range(net, noise.outputs[0], rough - 0.059, rough + 0.065), bs.inputs["Roughness"]
            )


def _outside():
    # A branch beyond the side window breaks up the direct patch of sunlight.
    # The window and branches are outside the view volume for the detail
    # cameras, leaving all simulated workpieces unobstructed.
    from artkit import wire

    rng = np.random.default_rng(13258)
    for side in (-1, 1):
        spine = []
        for k in range(8):
            u = k / 7.0
            point = np.array(
                [
                    -576 + 443 * u if side < 0 else 230 - 290 * u,
                    849,
                    544 - 275 * u + 49 * side * np.sin(u * 4),
                ]
            )
            point += rng.normal(0, 8, 3)
            spine.append(point)
            for s in [-1, 1]:
                base = point + rng.normal(0, 5, 3)
                L = 145 if k < 3 else 106
                direction = np.array([0.69 * s, 0.13, rng.uniform(-1.0, 0.77)])
                axis = np.array([-direction[2], 0.04, direction[0]])
                axis /= np.linalg.norm(axis)
                origin = base + direction * L * 0.57
                tip = origin + direction * L * 0.64
                coords = [base, origin + axis * 29.0, tip, origin - axis * 29.0]
                obj = mesh(None, "ink", np.array(coords), [[0, 1, 2], [0, 2, 3]], name="Outdoors")
                obj.visible_camera = False
        obj = wire(None, "ink", spine, 3.4, soft=True)
        obj.visible_camera = False


def wire_materials():
    """Use a Cycles pixel-width wire node on the actual triangulated bodies."""
    for key, mat in list(MATS.items()):
        if not key.startswith("milli/") and key not in ("Burnished brass", "Chamois lining"):
            continue
        if mat.get("edge_overlay"):
            continue
        mat["edge_overlay"] = True
        metal = mat.node_tree.nodes["Principled BSDF"].inputs["Metallic"].default_value > 0.5
        col = "eeb168" if metal else ("b5c2bd" if key.split("/")[-1] in SCANS else "c0c7cc")
        n = mat.node_tree.nodes
        n.clear()
        link = mat.node_tree.links.new
        shader = n.new("ShaderNodeBsdfPrincipled")
        shader.inputs["Roughness"].default_value = 0.641
        edge = n.new("ShaderNodeWireframe")
        edge.use_pixel_size = True
        edge.inputs["Size"].default_value = 1.14
        mix = n.new("ShaderNodeMixRGB")
        mix.inputs[1].default_value = (*linear(col), 1.0)
        mix.inputs[2].default_value = (*linear("132732"), 1.0)
        link(edge.outputs[0], mix.inputs[0])
        link(mix.outputs[0], shader.inputs["Base Color"])
        # A diffuse term preserves relief and a low uniform emissive term
        # keeps individual subpixel edges legible in the deep hinge rebates.
        emissive = n.new("ShaderNodeEmission")
        emissive.inputs["Strength"].default_value = 0.93
        link(mix.outputs[0], emissive.inputs[0])
        dual = n.new("ShaderNodeMixShader")
        dual.inputs[0].default_value = 0.787
        link(shader.outputs[0], dual.inputs[1])
        link(emissive.outputs[0], dual.inputs[2])
        link(dual.outputs[0], n.new("ShaderNodeOutputMaterial").inputs[0])
    SCENE.cycles.use_denoising = False
    SCENE.cycles.adaptive_threshold = 0.006
    SCENE.cycles.max_bounces = 2
    SCENE.view_settings.exposure = 0.095
