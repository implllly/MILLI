"""Life-size perspectives of settled inspection objects. Use the RGB interpreter."""

import argparse
import json
import time
from pathlib import Path

import numpy as np
from product_photo import SCENE, Matrix, bpy, stage

# product_photo initializes the RGB engine module path before artkit loads.
# isort: split
from artkit import mesh, paint, slab, wire


def room(cfg):
    base = stage(cfg)
    base.hide_render = True
    if cfg.names and all(n in ("cabinet", "chest") for n in cfg.names):
        from furniture_optics import furnish_room

        return furnish_room(cfg)
    for obj in SCENE.objects:
        if obj.type == "LIGHT":
            obj.hide_render = True
    from interior import area
    from rooms_art import daylight

    for name, c in [
        ("room", "e5e5df"),
        ("enamel", "eee9e1"),
        ("plaster", "d7d1c7"),
        ("reveal", "b09b87"),
        ("oak", "ab8e6c"),
    ]:
        paint(name, c, 0.57, grain=0.009, scale=0.87)
    paint("warm desk", (1.028, 0.942, 0.837), 0.48, grain=0.020, scale=1530.0, texture="plywood")
    paint(
        "cool desk",
        (1.182, 1.135, 0.981),
        0.509,
        grain=0.015,
        scale=1870.0,
        texture="wood_table_001",
    )
    paint("case veneer", (1.0, 0.852, 0.73), 0.41, grain=0.021, scale=863.0, texture="plywood")
    paint(
        "frame veneer",
        (1.13, 0.944, 0.811),
        0.454,
        grain=0.021,
        scale=1202.0,
        texture="wood_table_001",
    )
    paint(
        "woven box",
        (0.464, 0.51, 0.574),
        0.684,
        sheen=0.21,
        grain=0.038,
        scale=347.0,
        texture="leather_white",
    )
    daylight(108, 1, False)
    area(
        "North return", (-541.0, -122.0, 354.0), (0, 0, 46.0), 6.78, 436.0, 536.0, (0.81, 0.91, 1.0)
    )
    area(
        "Skylight",
        (-134.0, -372.0, 741.0),
        (110.0, -33.0, 72.0),
        4.29,
        483.0,
        682.0,
        (1.0, 0.925, 0.81),
    )
    for obj in SCENE.objects:
        if obj.type == "LIGHT" and obj.data.type == "SUN":
            obj.data.energy *= 1.34
    # Window and end walls outside the table and outside the reach volume.
    slab(None, "plaster", (865.0, 0, 123.0), (125.0, 2671.0, 2791.0))
    slab(None, "plaster", (-871.0, 0, 123.0), (125.0, 2671.0, 2791.0))
    slab(None, "reveal", (788.0, 0, -57.0), (43.0, 2592.0, 81.0), 3.6, 1.1)
    slab(None, "plaster", (0.0, -914.0, 0.0), (2767.0, 92.0, 2704.0))
    desk = slab(None, "warm desk", (0.0, 0.0, -17.0), (1496.0, 1270.0, 34.0), 10.0, 2.2)
    SCENE.camera.data.type = "PERSP"
    SCENE.camera.data.sensor_fit = "HORIZONTAL"
    SCENE.camera.data.sensor_width = 36.0
    SCENE.view_settings.exposure = -0.618
    return desk


def orient_camera(points, eye, focal, margin=1.166, aspect=4 / 3):
    z = np.asarray(eye, float)
    z /= np.linalg.norm(z)
    x = np.cross([0.0, 0.0, 1.0], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.column_stack([x, y, z])
    q = points @ R
    c = (q.max(0) + q.min(0)) / 2
    # Perspective fit with a per-vertex depth term, including the raised lid.
    for _ in range(3):
        rel = q - c
        extent = np.abs(rel[:, :2]) * [1, aspect]
        dist = np.max(2 * margin * focal / 36 * extent.max(1) + rel[:, 2])
        projected = rel[:, :2] / (dist - rel[:, 2:3])
        c[:2] += (projected.max(0) + projected.min(0)) * (dist * 0.5)
    SCENE.camera.matrix_world = (
        Matrix.Translation((R @ (c + [0.0, 0.0, dist])) * 0.001) @ Matrix(R).to_4x4()
    )
    SCENE.camera.data.lens = focal


def capture(folder, seed, cfg, desk):
    name = folder.name
    use_room = all(t in ("cabinet", "chest") for t in cfg.names)
    if not use_room:
        desk.data.materials[0] = bpy.data.materials["warm desk" if seed != 93 else "cool desk"]
    r = json.loads((folder / f"release-{seed}.json").read_text(encoding="utf8"))
    poses = r["settled"]["poses"]
    name_map = {"oak_satin": "case veneer", "wood_edge": "frame veneer", "linen_box": "woven box"}
    objects = []
    bybody = {}
    lead = []
    with np.load(folder / f"parts-{seed}.npz") as data:
        for i, (body, title, mat, smooth) in enumerate(r["items"]):
            p, R = poses[body]
            v = data["v" + str(i)] @ np.array(R).T + p
            if body.startswith("cord"):
                lead.append(p)
                if body == "cord18":
                    lead.append((v.mean(0) - p) * 2.0 + p)
                continue
            if use_room:
                from furniture_optics import material_mesh, pose

                obj = material_mesh(title, mat, data[f"v{i}"], data[f"f{i}"], smooth)
                pose(obj, p, R)
            else:
                obj = mesh(
                    None,
                    name_map.get(mat, "milli/" + mat),
                    v,
                    data["f" + str(i)],
                    smooth=smooth,
                    name=title,
                )
            objects.append(obj)
            bybody.setdefault(body, []).append(v)
    if lead:
        objects.append(
            wire(
                None,
                "milli/" + ("woven" if name.startswith("mac-") else "black_tpe"),
                lead,
                r["dimensions"]["cord_radius"],
                soft=True,
                segments=4,
            )
        )

    def shots():
        # All cameras use the measured body transforms. There are no subsequent
        # placement adjustments for a photograph.
        def gather(*keys):
            return np.vstack([v for n in keys for v in bybody[n]])

        if name in ("mac-usb", "mac-mag", "x230", "p52"):
            P, Q = poses["computer"]
            Q = np.asarray(Q)
            a = name.startswith("mac-")
            D = gather("plug")
            if a:
                yield "layout", gather("plug", "computer"), Q @ [-0.98, -0.95, 0.827], 59.0, 1.148
            else:
                # Rear three-quarter framing shows the loose cord and the actual rear port.
                yield "layout", gather("plug", "computer"), Q @ [-1.0, -0.923, 0.434], 66.0, 1.119
            port = np.array([[-3, -60, -5], [3, 30, 14], [-1, -5, 7]]) @ Q.T + P
            yield "access", np.vstack([D, port]), Q @ [-1.03, -0.53, 0.387], 64.0, 1.309
        if name == "jotter":
            yield "layout", gather(*bybody), [-0.658, -1.0, 1.719], 70.0, 1.223
            yield (
                "access",
                gather("cartridge", "spent", "barrel"),
                [0.187, -0.86, 0.694],
                63.0,
                1.231,
            )
        if name == "pods":
            yield "layout", gather(*bybody), [-0.264, -0.71, 1.313], 78.0, 1.224
            yield "access", gather(*bybody), [1.0, -0.166, 0.722], 72.0, 1.173
        if name in ("chest", "cabinet"):
            p, R = poses["lock"]
            R = np.asarray(R)
            yield "layout", gather(*bybody), R @ [-1.35, -0.943, 0.762], 61.0, 1.132
            zone = np.array([[-3, -16, -16], [3, 16, 16]]) @ R.T + p
            yield "access", np.vstack([gather("key"), zone]), R @ [-1.24, -0.86, 0.97], 61.0, 1.27

    for view, points, eye, focal, margin in shots():
        if cfg.only and view != cfg.only:
            continue
        orient_camera(points, eye, focal, margin)
        start = time.monotonic()
        p = folder / f"{view}-{seed}.png"
        SCENE.render.filepath = str(p)
        bpy.ops.render.render(write_still=True)
        print("MILLI", name, p.name, p.stat().st_size, flush=True)
        if cfg.gpu:
            time.sleep((time.monotonic() - start) * 0.838)
    for obj in objects:
        data = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        if not data.users:
            if isinstance(data, bpy.types.Curve):
                bpy.data.curves.remove(data)
            else:
                bpy.data.meshes.remove(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("names", nargs="+")
    parser.add_argument("--width", type=int, default=1440)
    parser.add_argument("--samples", type=int, default=28)
    parser.add_argument("--gpu", action="store_true")
    parser.add_argument("--only", choices=["layout", "access"])
    parser.add_argument("--seeds", nargs="+", type=int, default=[17])
    cfg = parser.parse_args()
    # The two sets have independent walls, tables and light rigs. Group mixed
    # runs so neither family inherits the lighting/materials of the other.
    original = cfg.names
    for timber in (False, True):
        cfg.names = [n for n in original if (n in ("chest", "cabinet")) == timber]
        if not cfg.names:
            continue
        desk = room(cfg)
        for name in cfg.names:
            for seed in cfg.seeds:
                capture(cfg.root / name, seed, cfg, desk)
        for obj in SCENE.objects:
            obj.hide_render = True


if __name__ == "__main__":
    main()
