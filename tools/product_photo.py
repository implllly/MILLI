"""Cycles photography of exported material surfaces. Use the MILLI RGB Python."""

import argparse
import json
import sys
import time
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine" / "milli_living"))
bpy.ops.wm.read_factory_settings(use_empty=True)
from artkit import DIR, SCENE, mesh, paint, put, slab
from interior import area
from product_palette import MATERIALS


def lens(view):
    z = np.array(view["eye"], dtype=float)
    z /= np.linalg.norm(z)
    x = np.cross([0.0, 0.0, 1.0], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    a = np.deg2rad(view["roll"])
    R = np.column_stack([x * np.cos(a) + y * np.sin(a), -x * np.sin(a) + y * np.cos(a), z])
    target = np.asarray(view["center"]) * 0.001
    return Matrix.Translation(target + z * max(0.065, view["span"] * 0.0018)) @ Matrix(R).to_4x4()


def stage(config):
    sc = SCENE
    sc.render.engine = "CYCLES"
    if config.gpu:
        pref = bpy.context.preferences.addons["cycles"].preferences
        pref.compute_device_type = "OPTIX"
        pref.refresh_devices()
        board = next(g for g in pref.devices if g.type == "OPTIX")
        for g in pref.devices:
            g.use = g.id == board.id and g.type == "OPTIX"
        sc.cycles.device = "GPU"
    sc.render.threads_mode = "FIXED"
    sc.render.threads = 6
    sc.render.resolution_x = config.width
    sc.render.resolution_y = config.width * 3 // 4
    sc.render.resolution_percentage = 100
    sc.render.image_settings.file_format = "PNG"
    sc.cycles.use_denoising = True
    sc.cycles.denoiser = "OPENIMAGEDENOISE"
    sc.cycles.samples = config.samples
    sc.cycles.seed = 1327
    sc.cycles.max_bounces = 7
    sc.cycles.transmission_bounces = 5
    sc.cycles.adaptive_threshold = 0.024
    sc.cycles.sample_clamp_indirect = 6.0
    sc.render.use_persistent_data = True
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"
    sc.view_settings.exposure = -0.35
    opt = bpy.data.cameras.new("Inspection camera")
    opt.type = "ORTHO"
    opt.clip_start = 0.0002
    opt.clip_end = 6.0
    sc.camera = put(bpy.data.objects.new("Camera", opt), None)
    w = bpy.data.worlds.new("North light")
    sc.world = w
    w.use_nodes = True
    nodes = w.node_tree.nodes
    hdr = nodes.new("ShaderNodeTexEnvironment")
    hdr.image = bpy.data.images.load(str(DIR / "maps" / "studio_small_09_1k.hdr"))
    w.node_tree.links.new(hdr.outputs[0], nodes["Background"].inputs["Color"])
    nodes["Background"].inputs["Strength"].default_value = 0.47
    paths = nodes.new("ShaderNodeLightPath")
    backing = nodes.new("ShaderNodeBackground")
    backing.inputs["Color"].default_value = (0.087, 0.112, 0.148, 1.0)
    backing.inputs["Strength"].default_value = 1.35
    mix = nodes.new("ShaderNodeMixShader")
    w.node_tree.links.new(paths.outputs["Is Camera Ray"], mix.inputs[0])
    w.node_tree.links.new(nodes["Background"].outputs[0], mix.inputs[1])
    w.node_tree.links.new(backing.outputs[0], mix.inputs[2])
    w.node_tree.links.new(mix.outputs[0], nodes["World Output"].inputs[0])
    area("Window", (-198, -184, 327), (0, 0, 12), 5.6, 276, 440, (1.0, 0.919, 0.81))
    area("Back edge", (166, 202, 181), (31, 0, 21), 3.8, 371, 43, (0.823, 0.92, 1.0))
    area("Soft bounce", (402, -65, 251), (58, 20, 27), 1.93, 262, 282, (1.0, 0.975, 0.93))
    for name, (rgb, r, m, opts) in MATERIALS.items():
        paint("milli/" + name, rgb, r, m, **opts)
    paint("linen", "bcb7ab", 0.78, grain=0.009, scale=0.26)
    return slab(None, "linen", (0, 0, -11.0), (2470.0, 2300.0, 22.0))


def photograph(folder, config, base):
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf8"))
    objects = []
    with np.load(folder / "surface.npz") as f:
        for i, s in enumerate(manifest["parts"]["surface"]):
            v = f[f"v{i}"]
            obj = mesh(
                None, "milli/" + s["material"], v, f[f"f{i}"], smooth=s["smooth"], name=s["label"]
            )
            objects.append((obj, s, np.min(v[:, 2])))
    for view in manifest["views"]:
        if view["layer"] != "surface" or (config.views and view["name"] not in config.views):
            continue
        floor = 9999.0
        for obj, s, low in objects:
            obj.hide_render = bool(
                view["select"]
                and s["body"] + ":" + s["zone"] not in view["select"]
                and s["body"] + ":*" not in view["select"]
            )
            if not obj.hide_render:
                floor = min(floor, float(low))
        base.hide_render = folder.name == "pods" or view["eye"][2] <= 0.01
        base.location.z = (
            (min(0.0, floor) - 11.0 - 0.015) * 0.001
            if view["table"]
            else (floor - 11.0 - max(1.7, view["span"] * 0.28)) * 0.001
        )
        SCENE.camera.matrix_world = lens(view)
        SCENE.camera.data.ortho_scale = view["span"] * 0.001
        start = time.monotonic()
        path = folder / (view["name"] + ".png")
        SCENE.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        print("MILLI", folder.name, view["name"], path.stat().st_size, flush=True)
        if config.gpu:
            time.sleep((time.monotonic() - start) * 0.89)
    for obj, _, _ in objects:
        data = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.meshes.remove(data)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("names", nargs="+")
    p.add_argument("--views", nargs="+")
    p.add_argument("--gpu", action="store_true")
    p.add_argument("--width", type=int, default=1400)
    p.add_argument("--samples", type=int, default=24)
    config = p.parse_args()
    base = stage(config)
    for model in config.names:
        photograph(config.root / model, config, base)


if __name__ == "__main__":
    main()
