"""Product meshes in link coordinates, shared by mounted and offline views."""

import bpy
import numpy as np
from artkit import DIR, MATS, frame, linear, mesh, paint
from furniture_grain import SCANS, planar, veneer
from product_palette import MATERIALS

MAPS = DIR / "furniture_assets"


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
                _range(net, noise.outputs[0], rough - 0.059, rough + 0.065),
                bs.inputs["Roughness"],
            )


def build(cfg, folder):
    for name, (rgb, rough, metal, options) in MATERIALS.items():
        paint("milli/" + name, rgb, rough, metal, **options)
    wood = cfg["category"] in ("chest", "cabinet")
    if wood:
        _veneers()
        _materials()
        _fine_relief("Burnished brass", "b69262", 0.353, 162, 0.0024, 3700, 0.116, metal=0.91)
    with np.load(folder / "shape.npz", allow_pickle=False) as data:
        for i, (body, title, mat, smooth) in enumerate(cfg["product"]):
            vertices = data[f"v{i}"]
            faces = data[f"f{i}"]
            if wood:
                obj = material_mesh(title, mat, vertices, faces, smooth)
                obj.parent = frame(body)
            else:
                mesh(frame(body), "milli/" + mat, vertices, faces, smooth=smooth, name=title)
