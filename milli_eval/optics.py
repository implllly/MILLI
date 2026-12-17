"""Freeze native scene descriptions, then send poses to trusted, offline Cycles workers."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image

from .common import ROOT, dumps, load, require

ENGINE = ROOT / "engine"
WORKERS = {
    "ethernet": "ethernet/renderer.py", "usb": "usbbay/render.py",
    "benchview": "benchview/worker.py", "fixtureview": "fixtureview/worker.py",
    "stationview": "stationview/worker.py", "life": "milli_living/cycles_worker.py",
}


def matrix(xyz, rotation):
    mat = np.eye(4)
    mat[:3, :3] = np.asarray(rotation).reshape(3, 3)
    mat[:3, 3] = np.asarray(xyz)*1000
    return mat.tolist()


def transforms(m, d):
    return {m.body(i).name: matrix(d.xpos[i], d.xmat[i]) for i in range(m.nbody) if m.body(i).name}


def _store(f, variant, cfg, path, parked=None):
    g = f.create_group("optics")
    g.attrs.update(worker=variant, profile=os.environ.get("MILLI_VISUAL_PROFILE", "legacy"),
                   visual_seed=os.environ.get("MILLI_VISUAL_SEED", ""))
    g["spec"] = dumps(cfg)
    g["parked"] = dumps(parked or {})
    for name in ("shape.npz", "geometry.npz"):
        if (path/name).is_file():
            g.create_dataset(name, data=np.fromfile(path/name, dtype="u1"), compression="gzip",
                             compression_opts=1)


def freeze(f, inner, model, requested):
    """After the verdict, copy data only. No scripts or paths from an evaluation are executed."""
    if requested == "mujoco":
        return
    env = getattr(inner, "native", None) or inner
    env = getattr(env, "unwrapped", env)
    eye = getattr(env, "eye", None) or getattr(env, "f", None)
    life = getattr(env, "renderer", None)
    if getattr(life, "path", None) is not None:
        path = Path(life.path)
        _store(f, "life", load(path/"config.json"), path)
        return
    camera = getattr(eye, "e", eye)
    if getattr(camera, "dd", None) is not None:
        path = Path(camera.dd)
        spec = load(path/"scene.json")
        source = type(camera).__module__.split(".")[0]
        variant = source if source in (*WORKERS, "openports", "precisionheader") else "usb"
        parked = {}
        if spec.get("task") == "m3" and getattr(eye, "d", None) is not None:
            # The registered M3 rig simulates the right chain only. The left arm
            # is a static visual asset, parked exactly as on the mounted views.
            from usbbay.bimanual import dual
            parked = {k: v for k, v in transforms(dual, eye.d).items() if k.startswith("left_link")}
        _store(f, variant, spec, path, parked)
        return
    if requested != "cycles":
        # Expansion tasks have independent collision and visual geometry.
        # Prefer their full drawing when RGB support is installed, even if
        # a proprioceptive policy never asked for an image.
        if not hasattr(getattr(env, "scene", None), "object_links"):
            return
        from engine.runtime_paths import RGB_PYTHON
        if not RGB_PYTHON.is_file():
            return
    # For non-visual policies, build supported review assets from the same live
    # drawing. Do not turn on any policy sensor to get these assets.
    with tempfile.TemporaryDirectory(prefix="milli-scene-") as folder:
        path = Path(folder)
        if hasattr(env, "scene") and hasattr(env.scene, "category"):
            from milli_living.render import description
            cfg = description(model, path, env.task.arm, env.scene)
            _store(f, "life", cfg, path)
        elif hasattr(env, "a") and hasattr(env, "c"):
            from ethernet.export import extract, segments
            c = env.c
            spec = dict(items={}, variation=0, dim=False, light=.92, warm=.018)
            if hasattr(c, "neighbors") and hasattr(c, "reach"):
                spec.update(scene="ethernet", shapes=extract(env.a, path), A=c.A, C=c.center().tolist(),
                            P=c.origin().tolist(), slot=c.slot, cord=c.cord, arm=c.k, leads=c.neighbors,
                            base=model.body_pos[1].tolist(), model="rc1")
                if c.cord:
                    spec["endLength"] = float(np.linalg.norm(np.diff(segments(c.z0, c.cord, c.reach), axis=0)[-1]))
                _store(f, "ethernet", spec, path)
            elif getattr(c, "item", "") in ("a", "c") and getattr(env, "arm", "") == "ac":
                shapes = [dict(type="robot", body=model.body(model.geom_bodyid[i]).name,
                               link=model.mesh(model.geom_dataid[i]).name) for i in range(model.ngeom)
                          if model.geom_group[i] == 2 and model.geom_type[i] == 7]
                spec.update(scene="usb", shapes=shapes, task={"a": "typea", "c": "typec"}[c.item],
                            C=c.origin.tolist(), A=np.deg2rad(c.angle), P=c.world(c.source()).tolist(),
                            points=c.cord+1)
                if getattr(c, "shield", None) == "formed4":
                    from contactgeo import c_inner
                    spec["inner"] = c_inner(model)
                _store(f, "usb", spec, path)


def _request(worker, spec, parked, scene, view, seq):
    m, d = scene.m, scene.d
    if worker == "life":
        # The native film camera is 4:3. Use its central 16:9 gate without resizing.
        f = 640 * view["K"][0] / view["resolution"][0]
        dist = np.linalg.norm(np.array(view["xyz_m"])-view["target_m"])
        camera = dict(name="review", xyz=view["xyz_m"], R=view["R"], K=[f, f, 319.5, 239.5],
                      focus=float(dist), fstop=16.)
        return dict(index=seq, camera=camera, poses={m.body(i).name: [d.xpos[i].tolist(), d.xquat[i].tolist()]
                                                    for i in range(1, m.nbody)})
    mats = {**parked, **transforms(m, d)}
    req = dict(camera="review_only", K=view["K"], reference=view["resolution"],
               mount=matrix(view["xyz_m"], view["R"]), transforms=mats, seq=seq)
    if worker == "ethernet" and spec.get("cord"):
        parts = [d.body(f"utp{i}") for i in range(spec["cord"])]
        cord = [part.xpos.copy()*1000 for part in parts]
        cord.append(cord[-1]-parts[-1].xmat.reshape(3, 3)[:, 0]*spec["endLength"])
        req["cord"] = np.asarray(cord).tolist()
    elif spec.get("task") in ("typec", "typea"):
        mats["cable"] = mats["plug"]
        n = spec["points"]-1
        wire = [d.body(f"usbcord{i}").xpos for i in range(n)]
        req["tether"] = (np.asarray(wire+[d.site("tail").xpos])*1000).tolist() if n else []
    return req


def _worker(kind, spec, folder):
    if kind == "openports":
        from openports.optical import program
        script = folder/"worker.py"
        script.write_text(program(), encoding="utf8")
        return script
    if kind == "precisionheader":
        from precisionheader.optical import board_assets, worker
        board_assets(folder, spec["part"]["diameter"])
        return worker(folder)
    return ENGINE / WORKERS[kind]


@contextmanager
def cycles(scene, view, cfg):
    from engine.runtime_paths import RGB_PYTHON
    require("optics" in scene.s, "missing native film description, use --video-renderer mujoco")
    require(RGB_PYTHON.is_file(), "install MILLI RGB support before rendering")
    g = scene.s["optics"]
    variant = g.attrs["worker"]
    spec = json.loads(g["spec"][()])
    parked = json.loads(g["parked"][()])
    life = variant == "life"
    spec.update(width=cfg["width"], spp=cfg["samples"], threads=cfg["threads"])
    env = dict(os.environ, MILLI_VISUAL_PROFILE=g.attrs["profile"], PYTHONNOUSERSITE="1",
               OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", CUDA_VISIBLE_DEVICES="")
    env.pop("MILLI_VISUAL_SEED", None)
    if g.attrs["visual_seed"]:
        env["MILLI_VISUAL_SEED"] = g.attrs["visual_seed"]
    if life:
        device = os.environ.get("MILLI_REPLAY_DEVICE", "CPU").upper()
        duty = float(os.environ.get("MILLI_REPLAY_DUTY", "1")) if device != "CPU" else 1.
        require(.01 <= duty <= 1 and device in ("CPU", "OPTIX", "CUDA", "METAL", "HIP", "ONEAPI"),
                "invalid replay device or duty cycle")
        if device != "CPU":
            env.pop("CUDA_VISIBLE_DEVICES")
            if "CUDA_VISIBLE_DEVICES" in os.environ:
                env["CUDA_VISIBLE_DEVICES"] = os.environ["CUDA_VISIBLE_DEVICES"]
        spec.update(samples=cfg["samples"], film=True, device=device, duty=duty)
    with tempfile.TemporaryDirectory(prefix="milli-review-") as tmp:
        folder = Path(tmp).resolve()
        (folder/("config.json" if life else "scene.json")).write_text(dumps(spec), encoding="utf8")
        for name in ("shape.npz", "geometry.npz"):
            if name in g:
                (folder/name).write_bytes(g[name][:].tobytes())
        sys.path.insert(0, str(ENGINE))
        before = Path.cwd()
        try:
            os.chdir(ENGINE)
            worker = _worker(variant, spec, folder)
        finally:
            os.chdir(before)
            sys.path.pop(0)
        proc = subprocess.Popen([str(RGB_PYTHON), "-u", str(worker), str(folder)], cwd=ENGINE,
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                bufsize=1, text=True, encoding="utf-8", errors="replace", env=env)
        prefix = "MILLI " if life else "PRECISIONCELL "

        def receive(kind):
            tail = []
            for line in proc.stdout:
                if line.startswith(prefix+kind+" "):
                    return json.loads(line.split(" ", 2)[2])
                tail = (tail+[line])[-16:]
            raise RuntimeError("review worker stopped\n"+"".join(tail))

        try:
            receive("READY")
            seq = 0

            def draw():
                nonlocal seq
                out = folder/"output.png"
                out.unlink(missing_ok=True)
                req = _request(variant, spec, parked, scene, view, seq)
                proc.stdin.write(dumps(req)+"\n")
                proc.stdin.flush()
                reply = receive("FRAME")
                require((reply["index"] == seq and reply["pixel_error"] <= .01) if life else
                        (reply["seq"] == seq and reply["projection"] < .004), "review projection mismatch")
                seq += 1
                with Image.open(out) as im:
                    if life:
                        w, h = view["resolution"]
                        y = (im.height-h)//2
                        im = im.crop((0, y, w, y+h))
                    return np.array(im.convert("RGB"))
            yield draw
        finally:
            try:
                if proc.poll() is None:
                    proc.stdin.write("quit\n")
                    proc.stdin.flush()
                proc.communicate(timeout=20)
            except (BrokenPipeError, subprocess.TimeoutExpired):
                proc.kill()
                proc.wait()
