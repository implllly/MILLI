"""State-to-Cycles adapter. Both observation and film use the same asset graph."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import numpy as np
import mujoco as mj
from PIL import Image
from scipy.spatial.transform import Rotation

from runtime_paths import RGB_PYTHON
from .roster import AC_PATH


def descriptor(model, path, platform):
    """Mesh in link coordinates, as compiled, including each mesh's inertial transform."""
    arrays, items = {}, []
    with np.load(AC_PATH/"surfaces.npz", allow_pickle=False) as scan:
        for i in range(model.ngeom):
            if model.geom_group[i] != 2:
                continue
            g = model.geom(i)
            link = model.body(int(model.geom_bodyid[i])).name
            code = str(i)
            material = int(model.geom_matid[i])
            rgb = (g.rgba[:3] if material < 0 else model.mat_rgba[material, :3]).tolist()
            rec = dict(code=code, link=link, rgb=rgb)
            if model.geom_type[i] == mj.mjtGeom.mjGEOM_MESH:
                j = int(model.geom_dataid[i])
                v, f = model.mesh_vertadr[j], model.mesh_faceadr[j]
                R = Rotation.from_quat(np.roll(g.quat, -1)).as_matrix()
                p = model.mesh_vert[v:v+model.mesh_vertnum[j]] @ R.T + g.pos
                triangles = model.mesh_face[f:f+model.mesh_facenum[j]]
                rec["source"] = model.mesh(j).name
                if platform == "ac":
                    # dual.xml uses simplified render meshes. Draw the original
                    # CAD in the same link frame and keep the registered colors.
                    raw = AC_PATH.parents[2]/"assets/acone/meshes"/(rec["source"]+".STL")
                    record = np.dtype([("n", "<3f"), ("v", "<9f"), ("group", "<u2")])
                    points = np.frombuffer(raw.read_bytes(), dtype=record, offset=84)["v"].reshape(-1, 3)
                    p, indices = np.unique(points, axis=0, return_inverse=True)
                    triangles = indices.reshape(-1, 3).astype(np.int32)
                arrays["v"+code] = p.astype(np.float32)
                arrays["f"+code] = triangles
                if platform == "ac" and link in scan.files:
                    idx = np.rint((p-scan[link+"_origin"])/float(scan["voxel"])).astype(int)
                    x, y, z = np.clip(idx, 0, np.array(scan[link].shape[:3])-1).T
                    arrays["c"+code] = scan[link][x, y, z]
            elif model.geom_type[i] == mj.mjtGeom.mjGEOM_BOX:
                rec["box"] = [g.pos.tolist(), g.size.tolist(), g.quat.tolist()]
            else:
                continue
            items.append(rec)
    np.savez(path/"geometry.npz", **arrays)
    return items


def description(model, path, platform, scene):
    """One asset graph for online RGB and post-evaluation Cycles playback."""
    cfg = dict(geometry=descriptor(model, path, platform), platform=platform,
               category=scene.category, layout=scene.layout, seed=int(scene.seed))
    if hasattr(scene, "kit"):
        for surface in scene.kit.surfaces:
            if surface.body not in scene.object_links:
                raise ValueError("Missing rigid body for " + surface.body)
        cfg.update(product=scene.kit.draw(path/"shape.npz"), layout={})
    elif hasattr(scene, "object_links"):
        from .domestic import geometry
        from engine.milli_robots.signals import plain
        cfg["layout"] = {"objects": plain(geometry(model, scene))}
    return cfg


class Renderer:
    def __init__(self, model, platform, scene, width, samples, threads, *, film=False):
        if not RGB_PYTHON.is_file():
            raise RuntimeError("Install MILLI RGB support before requesting images.")
        if not (width % 4 == 0 and 96 <= width <= 4096 and 1 <= samples <= 512
                and 1 <= threads <= 64):
            raise ValueError("invalid rendering budget")
        self.model, self.width, self.film = model, width, bool(film)
        # Replay acceleration is opt-in. It cannot change sensor packets,
        # their hashes, simulation timing or any policy score.
        device = os.environ.get("MILLI_REPLAY_DEVICE", "CPU").upper() if film else "CPU"
        if device not in ("CPU", "OPTIX", "CUDA", "METAL", "HIP", "ONEAPI"):
            raise ValueError("unknown Cycles backend")
        duty = float(os.environ.get("MILLI_REPLAY_DUTY", "1")) if device != "CPU" else 1.
        if not 0.01 <= duty <= 1.:
            raise ValueError("expected MILLI_REPLAY_DUTY in [0.01, 1]")
        self.order = 0
        self.temp = tempfile.TemporaryDirectory(prefix="milli_life_")
        self.path = Path(self.temp.name).resolve()
        cfg = description(model, self.path, platform, scene)
        cfg.update(width=width, samples=samples, threads=threads,
                   film=self.film, device=device, duty=duty)
        (self.path/"config.json").write_text(json.dumps(cfg), encoding="utf-8")
        worker = Path(__file__).resolve().with_name("cycles_worker.py")
        process_env = dict(os.environ, PYTHONNOUSERSITE="1", OMP_NUM_THREADS="1",
                           OPENBLAS_NUM_THREADS="1")
        if device == "CPU":
            process_env["CUDA_VISIBLE_DEVICES"] = ""
        self.proc = subprocess.Popen(
            [str(RGB_PYTHON), "-u", str(worker), str(self.path)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            bufsize=1, text=True, encoding="utf-8", errors="replace",
            env=process_env)
        try:
            self._read("READY")
        except BaseException:
            self.close()
            raise

    def _read(self, kind):
        tail = []
        for line in self.proc.stdout:
            if line.startswith("MILLI "+kind+" "):
                return json.loads(line.split(" ", 2)[-1])
            tail = (tail+[line])[-28:]
        raise RuntimeError("MILLI renderer stopped\n"+"".join(tail))

    def frame(self, d, camera):
        if camera["name"] == "review":
            if not self.film:
                raise ValueError("review is only available to the replay process")
        elif camera["name"] not in {self.model.cam(i).name for i in range(self.model.ncam)}:
            raise ValueError("unregistered sensor")
        transforms = {self.model.body(i).name: (d.xpos[i].tolist(), d.xquat[i].tolist())
                      for i in range(1, self.model.nbody)}
        req = dict(index=self.order, camera=camera, poses=transforms)
        self.proc.stdin.write(json.dumps(req)+"\n")
        self.proc.stdin.flush()
        meta = self._read("FRAME")
        if meta["index"] != self.order or meta["pixel_error"] > .01:
            raise RuntimeError("out of order or uncalibrated render")
        self.order += 1
        with Image.open(self.path/"output.png") as im:
            if im.size != (self.width, self.width*3//4):
                raise ValueError("bad render dimensions")
            return np.array(im.convert("RGB"))

    def observe(self, d, rig):
        if self.film:
            raise ValueError("a film renderer cannot serve a policy")
        images = {k["name"]: self.frame(d, k) for k in rig.poses(d)}
        return rig.validate(images, self.width)

    def close(self):
        try:
            if self.proc.poll() is None:
                try:
                    self.proc.stdin.write("quit\n")
                    self.proc.stdin.flush()
                except OSError:
                    # Windows may report EINVAL for the last write after a
                    # worker failure. Do not mask the worker's traceback.
                    pass
                try:
                    self.proc.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait()
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            self.proc.stdout.close()
        finally:
            self.temp.cleanup()
