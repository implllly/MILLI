"""Fixed, offline inspection views. No dependency on an environment or policy."""
from contextlib import contextmanager
import math
import os
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image

from .common import require, sha
from .evidence import Scene, frame_ticks
from .video import encode


def camera(scene, robot, width):
    """Use a deterministic fixture-side view. Extrinsics in metres, -Z forward, Y up."""
    scene.restore(0)
    # All camera decisions use the initial setup only, never the outcome.
    from engine.milli_robots import MODELS
    dual = robot in MODELS and MODELS[robot].dual
    if dual:
        target = np.array([.205, .019, .210])
        eye = np.array([.680, .558, .580])
        focal = .65
    else:
        target = np.array([.22, .0, .165])
        eye = np.array([.72, .43, .555])
        focal = .68
    m, d = scene.m, scene.d
    # Centre a compact single-arm station and allow room for taller platforms.
    active = [i for i in range(1, m.nbody) if m.body_jntnum[i] and
              m.body(i).name and not m.body(i).name.startswith(("utp", "usbcord"))]
    if active:
        xyz = d.xpos[active]
        low, high = xyz.min(axis=0), xyz.max(axis=0)
        if robot != "ac":
            delta = np.clip(.5*(low+high)-target, [-.3, -.28, -.12], [.3, .28, .65])
            target += delta
            eye += delta
    z = (eye - target) / np.linalg.norm(eye - target)
    x = np.cross([0., 0., 1.], z)
    x /= np.linalg.norm(x)
    R = np.column_stack((x, np.cross(z, x), z))
    if active:
        p = (d.xpos[active]-target) @ R
        distance = max(float(np.linalg.norm(eye-target)),
                       float(np.max(p[:, 2]+focal*np.maximum(np.abs(p[:, 0])/.46,
                                                              np.abs(p[:, 1])/.25)))+.045)
        eye = target + z*distance
    height = width * 9 // 16
    return dict(id="workcell-oblique-v1", xyz_m=eye.tolist(), target_m=target.tolist(),
                R=R.tolist(), convention="camera-to-world, -Z forward, +Y up",
                K=[width*focal, width*focal, (width-1)*.5, (height-1)*.5], resolution=[width, height])


@contextmanager
def fast_renderer(scene, view):
    """Rasterize only the detached MJB. Offscreen dimensions are display settings."""
    m, d, mj = scene.m, scene.d, scene.mj
    width, height = view["resolution"]
    m.vis.global_.offwidth, m.vis.global_.offheight = width, height
    m.vis.global_.fovy = math.degrees(2*math.atan(.5*height/view["K"][1]))
    m.vis.headlight.active = 1
    m.vis.headlight.ambient[:] = [.53, .53, .55]
    m.vis.headlight.diffuse[:] = [.65, .64, .61]
    m.vis.headlight.specular[:] = [.25, .25, .25]
    m.vis.quality.offsamples = min(4, m.vis.quality.offsamples)
    eye, focus = np.array(view["xyz_m"]), np.array(view["target_m"])
    R = np.asarray(view["R"])
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    cam.distance = np.linalg.norm(eye-focus)
    cam.lookat[:] = focus
    cam.azimuth = np.degrees(np.arctan2(*(focus-eye)[[1, 0]]))
    cam.elevation = -np.degrees(np.arcsin(R[2, 2]))
    opt = mj.MjvOption()
    opt.geomgroup[:] = 1
    opt.geomgroup[4:] = 0
    opt.sitegroup[:] = 0
    opt.flags[mj.mjtVisFlag.mjVIS_TRANSPARENT] = 0
    opt.flags[mj.mjtVisFlag.mjVIS_JOINT] = 0
    with mj.Renderer(m, width=width, height=height, max_geom=max(10000, m.ngeom*2)) as renderer:
        def render():
            renderer.update_scene(d, camera=cam, scene_option=opt)
            for c in renderer.scene.camera:
                c.pos[:] = eye
                c.forward[:] = -R[:, 2]
                c.up[:] = R[:, 1]
            return renderer.render()
        yield render


def snapshot(path, rgb):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, suffix=".partial", delete=False) as f:
        tmp = Path(f.name)
    try:
        Image.fromarray(rgb).save(tmp, format="PNG", compress_level=2)
        with Image.open(tmp) as im:
            require(np.array_equal(rgb, np.asarray(im)), "terminal PNG mismatch")
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def review_backend(ev, cfg):
    if cfg["renderer"] == "auto":
        return "cycles" if "optics" in ev.states else "mujoco"
    return cfg["renderer"]


def render(ev, job, cfg, path, last):
    scene = Scene(ev)
    states = scene.validate()
    view = camera(scene, job["robot"], cfg["width"])
    selected = frame_ticks(ev.times, cfg["fps"])
    backend = review_backend(ev, cfg)
    if backend == "cycles":
        from .optics import cycles
        engine = cycles(scene, view, cfg)
    else:
        require(backend == "mujoco", "invalid review renderer")
        engine = fast_renderer(scene, view)
    with engine as draw:
        def image(i):
            require(scene.restore(i, for_view=True) == states[i], "display state mismatch")
            rgb = draw()
            require(list(rgb.shape[1::-1]) == view["resolution"], "incorrect review size")
            return rgb
        info = encode(path, [ev.times[i] for i in selected], ev.duration,
                      (image(i) for i in selected), threads=cfg["threads"])
        snapshot(last, image(len(states)-1))
    info.update(role="review_only", origin="recorded_integration", camera=view, renderer=backend,
                model_sha256=ev.states.attrs["model_sha256"], mujoco=ev.states.attrs["mujoco"],
                ticks=selected, verified_states=len(states), terminal_sha256=sha(last))
    return info, states
