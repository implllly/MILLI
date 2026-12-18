"""Furniture plates from settled gravity trials and recorded opening trajectories.

Use --reference with a previous export of release-17 and play.json to transfer
only the physical camera transform, keeping the two product poses independent.
"""

import argparse
import json
import time
from pathlib import Path

import numpy as np
from product_release_photo import SCENE, Matrix, bpy, orient_camera, room

# isort: split
from furniture_optics import material_mesh, pose


def data(folder):
    state = json.loads((folder / "release-17.json").read_bytes())
    frames = json.loads((folder / "play.json").read_bytes())
    with np.load(folder / "parts-17.npz") as bank:
        pieces = [(row, bank[f"v{i}"], bank[f"f{i}"]) for i, row in enumerate(state["items"])]
    return state, frames, pieces


def cloud(pieces, poses, bodies=None):
    out = []
    for (name, *_), v, _ in pieces:
        if bodies and name not in bodies:
            continue
        p, q = poses[name]
        out.append(v @ np.asarray(q).T + p)
    return np.vstack(out)


def cameras(name, content, *, historic=False):
    state, frames, parts = content
    closed = state["settled"]["poses"]
    p, R = closed["lock"]
    R = np.asarray(R)
    cab = name == "cabinet"
    result = {}

    def add(key, points, eye, focal=61.0, gap=1.135):
        orient_camera(points, eye, focal, gap)
        result[key] = [np.array(SCENE.camera.matrix_world).tolist(), focal]

    add("closed", cloud(parts, closed), R @ [-1.35, -0.943, 0.762], gap=1.132)
    # Identical to the two camera definitions in product_turn_photo.
    first = frames[0]["poses"]
    p, A = first["lock"]
    A = np.asarray(A)
    wide = np.vstack(
        [cloud(parts, f["poses"]) for f in [frames[0], frames[36], frames[88], frames[-1]]]
    )
    near = [cloud(parts, f["poses"], {"key"}) for f in [frames[0], frames[36], frames[88]]]
    near.append(np.array([[1, -19, -16], [1, 19, 16], [-2, -19, 16], [-2, 19, -16]]) @ A.T + p)
    add("lock", np.vstack(near), A @ [-1.014, 0.932, 0.326], 70.0, 1.33)
    add("open", wide, A @ ([-1.47, 1.18, 0.764] if cab else [-1.384, 0.702, 0.883]))
    add(
        "front",
        cloud(parts, closed),
        R @ ([-1.54, 0.619, 0.592] if cab else [-1.39, -0.761, 0.915]),
        55.0,
        1.208,
    )
    end = frames[-1]["poses"]
    add(
        "inside",
        cloud(parts, end),
        A @ ([-1.1, 1.657, 0.625] if cab else [-1.535, 0.483, 1.247]),
        61.0,
        1.165,
    )
    add(
        "oblique",
        cloud(parts, end),
        A @ ([-1.325, 0.465, 0.813] if cab else [-1.325, -0.783, 1.01]),
        58.0,
        1.157,
    )
    if historic:
        return result
    add(
        "hero",
        cloud(parts, end),
        A @ ([-1.58, 0.805, 0.541] if cab else [-1.419, -0.72, 1.498]),
        59.0,
        1.138,
    )
    add(
        "study",
        cloud(parts, end),
        A @ ([-1.385, 0.885, 0.337] if cab else [-1.153, 0.415, 1.452]),
        68.0,
        1.111,
    )

    def details(prefix, pose):
        return cloud([item for item in parts if item[0][1].startswith(prefix)], pose)

    add(
        "hinge",
        details(("door hinge 1" if cab else "box hinge -1"), end),
        A @ ([-1.0, 2.22, 0.45] if cab else [-1.0, 0.415, 0.427]),
        72.0,
        1.414,
    )
    add(
        "latch",
        details((("2100 bottom", "2100 cover", "2100 bolt") if cab else "catch"), end),
        A @ ([-0.76, 1.0, 0.359] if cab else [-1.04, 0.74, 0.234]),
        69.0,
        1.435,
    )
    add(
        "finish",
        details(
            ("turned handle", "knob rose") if cab else ("ring bolster", "tray divider 1"),
            closed if cab else end,
        ),
        A @ ([-1.24, -1.21, 0.724] if cab else [-0.47, 0.295, 1.29]),
        69.0,
        2.19 if cab else 1.38,
    )
    return result


def focus(points, fstop):
    lens = SCENE.camera.data
    M = np.array(SCENE.camera.matrix_world)
    depth = M[:3, 2] @ (M[:3, 3] - np.asarray(points) * 0.001)
    lens.dof.use_dof = fstop > 0
    lens.dof.aperture_fstop = max(1.0, fstop)
    lens.dof.aperture_blades = 9
    lens.dof.focus_distance = max(0.012, depth)


def frame(cfg, name):
    state, frames, parts = contents = data(cfg.root / name)
    angles = cameras(name, contents)
    ref = cfg.reference
    if ref:
        original = cameras(name, data(ref / name), historic=True)
        for key in ["closed", "lock", "open"]:
            angles[key] = original[key]
    cab = name == "cabinet"
    folder = cfg.out / name
    folder.mkdir(parents=True, exist_ok=True)
    objects = []
    if cfg.wire:
        from furniture_optics import wire_materials

        wire_materials()
    for (body, title, mat, smooth), v, f in parts:
        objects.append((body, material_mesh(title, mat, v, f, smooth)))
    (folder / "cameras.json").write_text(json.dumps(angles, indent=1), encoding="utf8")
    for shot in cfg.views:
        if shot in ("closed", "front"):
            poses = state["settled"]["poses"]
        elif shot == "lock":
            poses = frames[49]["poses"]
        else:
            poses = frames[-1]["poses"]
        for body, obj in objects:
            pose(obj, *poses[body])
        if cab and shot == "finish":
            for body, obj in objects:
                pose(obj, *state["settled"]["poses"][body])
        camera, lens = angles[shot]
        SCENE.camera.matrix_world = Matrix(camera)
        SCENE.camera.data.lens = lens
        p, R = poses["cabinet" if cab else "lock"]
        if shot == "lock":
            pt = np.array(p) + np.array(R) @ [-8, 0, 0]
        else:
            pt = np.array(p) + np.array(R) @ ([45, -120, -8] if cab else [47, 0, 5])
        focus(pt, 0 if shot in ("lock", "hinge", "latch", "finish") or cfg.wire else cfg.fstop)
        path = folder / (shot + ".png")
        SCENE.render.filepath = str(path)
        t = time.monotonic()
        bpy.ops.render.render(write_still=True)
        print("MILLI", name, shot, path.stat().st_size, round(time.monotonic() - t, 2), flush=True)
        if cfg.gpu:
            time.sleep((time.monotonic() - t) * cfg.rest)
    for _, obj in objects:
        m = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.meshes.remove(m)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("names", nargs="+", choices=["chest", "cabinet"])
    p.add_argument(
        "--views", nargs="+", default=["closed", "open", "inside", "lock", "front", "oblique"]
    )
    p.add_argument("--reference", type=Path)
    p.add_argument(
        "--wire", action="store_true", help="Draw real indexed triangle boundaries over clay"
    )
    p.add_argument("--width", type=int, default=1600)
    p.add_argument("--samples", type=int, default=64)
    p.add_argument("--fstop", type=float, default=13.0)
    p.add_argument("--rest", type=float, default=0.6)
    p.add_argument("--gpu", action="store_true")
    p.add_argument(
        "--return-light",
        action="store_true",
        help="Light from adjacent wall for interior detail views",
    )
    cfg = p.parse_args()
    room(cfg)
    if cfg.return_light:
        from interior import area

        area(
            "Library wall",
            (-634, 192, 293),
            (110, -20, 113),
            4.03,
            509.0,
            460.0,
            (0.88, 0.946, 1.0),
        )
    cfg.out.mkdir(exist_ok=True, parents=True)
    for n in cfg.names:
        frame(cfg, n)


if __name__ == "__main__":
    main()
