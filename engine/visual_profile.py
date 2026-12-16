"""Process-local Cycles presets. No import of MuJoCo or policy state."""
import os
import random

PROFILES = ("legacy", "light", "material", "realistic", "fast", "cinematic")


def profile():
    name = os.environ.get("MILLI_VISUAL_PROFILE", "legacy")
    if name not in PROFILES:
        raise ValueError(f"Unknown MILLI_VISUAL_PROFILE={name!r}. Choose one of {PROFILES}")
    return name


def light_seed():
    seed = os.environ.get("MILLI_VISUAL_SEED")
    if seed is not None and (not seed.isascii() or not seed.isdecimal() or len(seed) > 10):
        raise ValueError("MILLI_VISUAL_SEED expects 1 to 10 decimal digits")
    return None if seed is None else int(seed)


def stamp():
    """The visual revision belongs to the evaluator, never to the policy observation."""
    name = profile()
    if name == "legacy":
        return ""
    seed = light_seed()
    return "visual-v1-" + name + ("" if seed is None else f"-s{seed}")


def record(tag):
    visual = stamp()
    if visual and tag["options"]["observation"].startswith("rgb"):
        tag["visual_profile"] = visual


def check(tag):
    if tag["options"]["observation"].startswith("rgb") and tag.get("visual_profile", "") != stamp():
        raise ValueError("Use the same MILLI_VISUAL_PROFILE and MILLI_VISUAL_SEED as the recording")


def _variation(scene):
    # One draw for all cameras and all frames. Never derive light from action
    # state, episode ID, the layout seed, or a secret target pose.
    seed = light_seed()
    if seed is None:
        return
    rng = random.Random(str(seed))
    scene.view_settings.exposure += rng.uniform(-.18, .18)
    warmth = rng.uniform(-.046, .046)
    for obj in sorted(scene.objects, key=lambda ob: ob.name):
        if obj.type == "LIGHT" and not obj.hide_render:
            lamp = obj.data
            lamp.energy *= rng.uniform(.84, 1.16)
            r, g, b = lamp.color
            lamp.color = (min(1., r*(1.+warmth)), g, min(1., b*(1.-warmth)))


def _cad_normals(g):
    """Smooth imported STL facet normals only across shallow bends on robot links."""
    import numpy as np
    links = {part["body"] for part in g["cfg"]["shapes"] if part["type"] == "robot"}
    for body in links:
        for obj, _ in g["graph"].get(body, ()):
            if obj.type != "MESH" or not obj.data.materials:
                continue
            material = obj.data.materials[0]
            if material != g["base"] and material != g["pale"]:
                continue
            mesh = obj.data
            mesh.polygons.foreach_set("use_smooth", np.ones(len(mesh.polygons), dtype=bool))
            if hasattr(mesh, "set_sharp_from_angle"):
                mesh.set_sharp_from_angle(angle=.52)
            else:
                mesh.use_auto_smooth = True
                mesh.auto_smooth_angle = .52
            mesh.update()


def configure(scene, enhance, context):
    """Apply one cumulative stage. Keep the caller's resolution and sample budget."""
    name = profile()
    if name == "legacy":
        return
    stage = "realistic" if name in ("fast", "cinematic") else name
    enhance(context, stage)
    if stage == "realistic" and "graph" in context:
        _cad_normals(context)
    _variation(scene)
    cycles = scene.cycles
    if name == "fast":
        cycles.max_bounces = 5
        cycles.diffuse_bounces = 1
        cycles.glossy_bounces = 2
        cycles.adaptive_threshold = .08
    elif name == "cinematic":
        cycles.max_bounces = 12
        cycles.diffuse_bounces = 5
        cycles.glossy_bounces = 6
        cycles.transmission_bounces = 10
        cycles.adaptive_threshold = .012
