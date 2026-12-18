"""Cycles front view of the force-driven test. Uses recorded MJCF body poses verbatim."""

import argparse
import json
import time
from pathlib import Path

import numpy as np
from product_release_photo import SCENE, Matrix, bpy, orient_camera, room


def film(cfg, name):
    folder = cfg.root / name
    dest = cfg.out / name
    dest.mkdir(parents=True, exist_ok=True)
    frames = json.loads((folder / "play.json").read_text(encoding="utf8"))
    parts = json.loads((folder / "release-17.json").read_text(encoding="utf8"))["items"]
    from furniture_optics import material_mesh
    from product_furniture_photo import focus

    objects = []
    with np.load(folder / "parts-17.npz") as data:
        for i, (body, title, mat, smooth) in enumerate(parts):
            v = data[f"v{i}"]
            obj = material_mesh(title, mat, v, data[f"f{i}"], smooth)
            objects.append((body, obj, v))
    first = frames[0]["poses"]["lock"]
    p0, R = np.array(first[0]), np.array(first[1])
    cabinet = name == "cabinet"
    # Two fixed cameras. Establish perspective bounds with the complete
    # opening arc, avoiding an artificial camera pull during the load test.
    near = []
    wide = []
    for f in [frames[0], frames[36], frames[88], frames[-1]]:
        for body, obj, vertices in objects:
            p, q = f["poses"][body]
            pt = vertices @ np.array(q).T + p
            if body == "key" and f is not frames[-1]:
                near.append(pt)
            wide.append(pt)
    near.append(np.array([[1, -19, -16], [1, 19, 16], [-2, -19, 16], [-2, 19, -16]]) @ R.T + p0)
    orient_camera(np.vstack(near), R @ [-1.014, 0.932, 0.326], 70.0, 1.33)
    close = SCENE.camera.matrix_world.copy()
    eye = [-1.47, 1.18, 0.764] if cabinet else [-1.384, 0.702, 0.883]
    if not cfg.original_camera:
        eye = [-1.142, 1.574, 0.728] if cabinet else [-1.434, 0.559, 1.158]
    orient_camera(
        np.vstack(wide),
        R @ eye,
        61.0,
        1.135,
    )
    whole = SCENE.camera.matrix_world.copy()
    for idx, f in enumerate(frames):
        if cfg.preview and idx not in (0, 49, 99, 111, len(frames) - 1):
            continue
        file = dest / f"{idx:04d}.png"
        if file.is_file() and file.stat().st_size > 8192:
            continue
        for body, obj, _ in objects:
            p, q = f["poses"][body]
            obj.matrix_world = Matrix.Translation(np.array(p) * 0.001) @ Matrix(q).to_4x4()
        if f["t"] < 2.27:
            SCENE.camera.matrix_world = close
            SCENE.camera.data.lens = 70.0
            SCENE.camera.data.dof.use_dof = False
        else:
            SCENE.camera.matrix_world = whole
            SCENE.camera.data.lens = 61.0
            focus(p0 + R @ ([45, -120, -8] if cabinet else [47, 0, 5]), 16.0)
        start = time.monotonic()
        SCENE.render.filepath = str(file)
        bpy.ops.render.render(write_still=True)
        elapsed = time.monotonic() - start
        print("MILLI", name, idx, file.stat().st_size, "%.2f" % elapsed, flush=True)
        if cfg.gpu:
            time.sleep(cfg.rest * elapsed)
    for _, obj, _ in objects:
        data = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        if not data.users:
            bpy.data.meshes.remove(data)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("names", nargs="+")
    p.add_argument("--width", type=int, default=960)
    p.add_argument("--samples", type=int, default=14)
    p.add_argument("--gpu", action="store_true")
    p.add_argument("--preview", action="store_true")
    p.add_argument("--original-camera", action="store_true", help="Use historical wide shot")
    p.add_argument("--rest", type=float, default=0.5)
    cfg = p.parse_args()
    room(cfg)
    SCENE.render.image_settings.file_format = "PNG"
    SCENE.render.image_settings.compression = 11
    SCENE.render.image_settings.color_mode = "RGB"
    SCENE.cycles.max_bounces = 4
    SCENE.render.use_persistent_data = True
    for n in cfg.names:
        film(cfg, n)


if __name__ == "__main__":
    main()
