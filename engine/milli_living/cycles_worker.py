"""Private Cycles renderer. The image and physics process do not share state."""
import json
import math
import os
from pathlib import Path
import sys
import time

folder = Path(sys.argv[1])
cfg = json.loads((folder/"config.json").read_text(encoding="utf-8"))
# The ARM launcher has already selected CPUs before exec'ing Blender. Keep its
# complete mask, including explicit and externally managed affinity settings.
if not getattr(sys, "_milli_external_oidn", False) and hasattr(os, "sched_getaffinity"):
    allowed = sorted(os.sched_getaffinity(0))
    os.sched_setaffinity(0, set(allowed[:cfg["threads"]]))

import bpy
bpy.ops.wm.read_factory_settings(use_empty=True)
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Quaternion, Vector
import artkit
from artkit import ROOTS, SCENE as s, put, DIR
from interior import palette, attach_robot, interior

external = getattr(sys, "_milli_external_oidn", False)
if external:
    sys.path.insert(0, str(DIR.parent/"usbbay"))
    import steady
s.render.engine = "CYCLES"
s.cycles.device = "CPU"
device = cfg.get("device", "CPU")
if device != "CPU":
    if not cfg["film"] or external:
        raise ValueError("GPU replay requires the native bpy runtime")
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = device
    prefs.refresh_devices()
    candidates = [d for d in prefs.devices if d.type == device]
    if not candidates:
        raise RuntimeError(f"no {device} device available for Cycles")
    # Select exactly one of the devices visible to the process.
    for d in prefs.devices:
        d.use = (d.id == candidates[0].id and d.type == device)
    s.cycles.device = "GPU"
s.render.threads_mode = "FIXED"
s.render.threads = cfg["threads"]
s.render.resolution_x = cfg["width"]
s.render.resolution_y = cfg["width"]*3//4
s.render.resolution_percentage = 100
s.render.use_persistent_data = True
s.render.film_transparent = False
s.render.image_settings.file_format = "PNG"
s.render.image_settings.color_mode = "RGBA"
s.render.image_settings.compression = 8
s.render.filepath = str(folder/"output.png")
s.cycles.samples = cfg["samples"]
s.cycles.seed = 3271
s.cycles.max_bounces = 9
s.cycles.glossy_bounces = 4
s.cycles.transmission_bounces = 7
s.cycles.diffuse_bounces = 3
s.cycles.use_adaptive_sampling = True
s.cycles.adaptive_threshold = .025
s.cycles.sample_clamp_indirect = 4.
s.cycles.use_denoising = not external
if not external:
    s.cycles.denoiser = "OPENIMAGEDENOISE"
    if device == "OPTIX" and hasattr(s.cycles, "denoising_use_gpu"):
        s.cycles.denoising_use_gpu = True
else:
    s.view_layers[0].cycles.denoising_store_passes = True
s.view_settings.view_transform = "AgX"
s.view_settings.look = "AgX - Medium High Contrast"
s.view_settings.exposure = -.3
artkit.MAST_CUTOUT = cfg["platform"] == "tianji"
palette()
if cfg["category"] == "yellow_leaf":
    from balcony_art import build as balcony
    balcony(cfg)
    s.view_settings.exposure = -.11
elif "objects" in cfg["layout"] or "product" in cfg:
    from rooms_art import build as room
    room(cfg)
else:
    interior(cfg)
attach_robot(cfg, folder)
if "product" in cfg:
    from product_art import build as product
    product(cfg, folder)
elif "objects" in cfg["layout"]:
    from domestic_art import build
elif cfg["category"] == "photo":
    from photo_art import build
elif cfg["category"] == "buds":
    from buds_art import build
elif cfg["category"] == "desk":
    from desk_art import build
elif cfg["category"] == "stapler":
    from staple_art import build
elif cfg["category"] == "wardrobe":
    from wardrobe_art import build
elif cfg["category"] == "laundry":
    from laundry_art import build
else:
    raise ValueError("unknown workcell")
if "product" not in cfg:
    build(cfg["layout"])
if os.environ.get("MILLI_VISUAL_PROFILE", "legacy") != "legacy":
    sys.path.insert(0, str(DIR.parent))
    from visual_profile import configure
    from realism import enhance
    configure(s, enhance, cfg)
opt = bpy.data.cameras.new("Calibrated sensor")
opt.sensor_width = 36.
opt.sensor_fit = "HORIZONTAL"
opt.clip_end = 6.
# Glass on L5 and Gen3 reaches up to 4.1 mm in front of the optical center. AC's D405 lenses
# reach 4.17 mm. Clip the cover in its own view without moving the sensor.
wrist_near = .005 if cfg["platform"] in ("l5", "kinova_gen3") else .003
if cfg["platform"] == "ac" and any(g.get("name") for g in cfg["geometry"]):
    wrist_near = .005
cam = put(bpy.data.objects.new("Sensor", opt), None)
s.camera = cam


def render(req):
    if cfg["category"] in ("laptop_power", "laptop_usbc"):
        from power_art import update
        update(req["poses"])
    if cfg["category"] == "remote":
        from remote_art import update
        update(req["poses"])
    if cfg["category"] == "zip_bag":
        from zip_art import update
        update(req["poses"])
    if cfg["category"] == "shirt":
        from shirt_art import update
        update(req["poses"])
    if cfg["category"] == "wardrobe":
        from wardrobe_art import update
        update(req["poses"])
    for name, obj in ROOTS.items():
        xyz, q = req["poses"][name]
        obj.location = xyz
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = Quaternion(q)
    a = req["camera"]
    film = a["name"] == "review"
    if film and not cfg["film"]:
        raise ValueError("review disabled")
    cam.matrix_world = Matrix.Translation(a["xyz"]) @ Matrix(a["R"]).to_4x4()
    opt.clip_start = .006 if a["name"] == "head" else .003 if film else wrist_near
    fx, fy, cx, cy = a["K"]
    ratio = fx/fy
    s.render.pixel_aspect_x = max(1., 1./ratio)
    s.render.pixel_aspect_y = max(1., ratio)
    opt.lens = fx*36./640
    opt.shift_x = (319.5-cx)/640.
    opt.shift_y = ratio*(cy-239.5)/640.
    opt.dof.use_dof = film
    if film:
        opt.dof.focus_distance = a["focus"]
        opt.dof.aperture_fstop = a.get("fstop", 12.)
        opt.dof.aperture_blades = 9
    bpy.context.view_layer.update()
    errors = []
    for u, v, depth in [(15., 27., .25), (320., 240., .12), (625., 441., .53)]:
        world = cam.matrix_world @ Vector(((u-cx)*depth/fx, -(v-cy)*depth/fy, -depth))
        p = world_to_camera_view(s, cam, world)
        errors.append(math.hypot(640*p.x-.5-u, 480*(1-p.y)-.5-v))
    if external:
        steady.record(bpy, s, folder, {"seq": req["index"]})
    else:
        bpy.ops.render.render(write_still=True)
    return dict(index=req["index"], pixel_error=max(errors))


print("MILLI READY {}", flush=True)
for line in sys.stdin:
    if line.strip() == "quit":
        break
    t = time.monotonic()
    result = render(json.loads(line))
    # Frame pacing controls the duty cycle, not instantaneous GPU occupancy.
    if cfg.get("duty", 1.) < 1.:
        time.sleep((time.monotonic()-t)*(1./cfg["duty"]-1.))
    print("MILLI FRAME "+json.dumps(result), flush=True)
if external:
    steady.close()
