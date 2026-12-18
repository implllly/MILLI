"""Export the same household products used by the simulator for offline review.

The GLBs use metres and Y up. Source coordinates, bounds and camera spans in
the manifest are millimetres with Z up. Inspection poses never change resets.
"""

import argparse
import json
from pathlib import Path

import numpy as np

import milli_sim

I = np.eye(3)
ZERO = (0.0, 0.0, 0.0)


def reference(name):
    from milli_living.modelkit import rot

    if name == "jotter":
        from milli_living.jotter_design import make

        kit = make(False)
        poses = {
            "barrel": ([0, 0, 5.0], I),
            "button_half": ([82.0, 0, 5.0], I),
            "spring": ([5.2, 0, 5.0], I),
            "cartridge": ([15.0, -21.0, 3.0], I),
        }
        views = [
            shot("full", [69.0, -8, 4.0], [-0.32, -0.78, 1.51], 166.0, table=True, roll=-11),
            shot("nose", [0.54, 0, 5.0], [-1.0, -0.76, 0.54], 7.8, "barrel:exit"),
            shot("point", [18.0, -21.0, 3.0], [-0.81, -1.0, 0.58], 8.7, "cartridge:point"),
            shot("thread", [74.8, 0, 5.0], [0.61, -1.0, 0.48], 15.9, "barrel:coupling"),
            shot("female", [83.3, 0, 5.0], [-1.0, -0.6, 0.34], 14.2, "button_half:coupling"),
            shot("tail", [110.1, -21.0, 3.0], [0.71, -1.0, 0.38], 11.6, "cartridge:tail"),
            shot("guide", [0.54, 0, 5.0], [-1.0, -0.76, 0.54], 7.8, "barrel:exit", hits=True),
            shot(
                "thread-contact",
                [74.8, 0, 5.0],
                [0.61, -1.0, 0.48],
                15.9,
                "barrel:coupling",
                hits=True,
            ),
            shot(
                "paired",
                [79.5, 0, 5.0],
                [0.02, -0.92, 0.45],
                26.0,
                "barrel:coupling button_half:coupling barrel:grip button_half:cap",
            ),
        ]
    elif name in ("cabinet", "chest"):
        from milli_living.furniture_key import make

        kit = make(name)
        large = name == "chest"
        R = rot("y", 90) @ rot("x", 90)
        L = kit.dims["key_length"]
        p = [14.0, 4.0, 23.55 if large else 21.45]
        poses = {"key": ([-5.5, -8, 1.236 if large else 1.136], I), "rotor": (p, R), "lock": (p, R)}
        blade = [-16.0, -8.0, 1.34]
        eye = [0.39, -0.67, 1.12]
        views = [
            shot(
                "full",
                [-12.4, -2.0, 9.0],
                [-0.42, -0.76, 1.62],
                99.0 if large else 94.0,
                table=True,
                roll=-5,
            ),
            shot("blade", blade, eye, 28.0 if large else 26.0, "key:teeth"),
            shot("flute", [-10.5, -8.0, 1.32], [1.0, -0.42, 0.48], 14.6, "key:teeth"),
            shot("bow", [-L + 3.2, -8, 1.4], [0.3, -0.5, 1.7], 38.0 if large else 32.0, "key:*"),
            shot("face", p, [0.02, -0.26, 1.0], 30.8, "rotor:* lock:*"),
            shot("slot", p, [0.08, -0.16, 1.0], 12.6, "rotor:keyway"),
            shot("profile", blade, eye, 28.0 if large else 26.0, "key:teeth key:flank", hits=True),
            shot("guide", p, [0.08, -0.16, 1.0], 12.6, "rotor:keyway", hits=True),
            shot("reverse", [-5.5 - L / 2, -8.0, 1.18], [0.21, -0.24, -1.65], L * 1.22, "key:*"),
        ]
    elif name in ("mac-mag", "mac-usb", "p52", "x230"):
        from milli_living.power_design import make

        kit = make(name, with_cable=True)
        z = kit.dims["inlet_height"]
        low = kit.dims["rest_height"]
        mac = name.startswith("mac-")
        dx = -43 if mac else -79
        dy = -31 if mac else -16
        center = (
            np.array([155.42, -kit.dims["port_from_midline"], 0])
            if mac
            else np.array(kit.dims["origin"]) + [0, 0, z]
        )
        plug = [dx, dy, low]
        poses = {"computer": ([0, 0, z], I), "plug": (plug, I), "lead": (plug, I)}
        close = {"mac-mag": 21.4, "mac-usb": 12.1, "p52": 17.63, "x230": 13.70}[name]
        cen = [0, 0, z]
        depth = kit.dims["usable_depth"]
        head = [dx - depth * 0.34, dy, low]
        front = [-0.982, -0.418, 0.309]
        end = [1, 0.493, 0.305]
        views = [
            shot(
                "full",
                list(center + ([-29.0, 15.0, 62.0] if mac else [-2.0, 0.0, 66.0])),
                [-0.73, -1.08, 0.995] if mac else [1.16, -0.65, 0.985],
                558 if mac else 615 if name == "p52" else 513,
                table=True,
            ),
            shot(
                "side",
                [0, -21.0, z + 3.0] if mac else [0, 19, z + 4.0],
                [-1.0, -0.436, 0.282],
                91.0 if mac else 133.0,
                "computer:*",
                table=True,
            ),
            shot(
                "approach",
                [(dx - 14.0) / 2, dy / 2, z * 0.75],
                [-0.858, -0.95, 0.907],
                124.0 if mac else 192.0,
                table=True,
            ),
            shot(
                "plug",
                [dx - (depth + 12.0), dy, low],
                [0.576, -1.0, 0.68],
                55.5 if mac else 74.0,
                "plug:* lead:*",
                table=True,
            ),
            shot("socket", cen, front, close, "computer:inlet"),
            shot("lips", cen, [-1.0, -0.133, 0.092], close * 0.94, "computer:*"),
            shot("tip", head, end, close * 1.095, "plug:tip"),
            shot("detail", plug, [1.0, 0.135, 0.188], close * 1.274, "plug:*"),
            shot("guide", cen, front, close, "computer:inlet", hits=True),
            shot("shell", head, end, close * 1.095, "plug:tip", hits=True),
        ]
        if not mac:
            views.append(
                shot(
                    "rear",
                    [-32.0, 3.0, z + 2.0],
                    [-1.0, -0.519, 0.431],
                    211.0 if name == "p52" else 205.0,
                    table=True,
                )
            )
            views.append(
                shot(
                    "back",
                    [-21.0, kit.dims["port_from_midline"] * 0.75, z + 53.0],
                    [-1.5, 0.734, 0.398],
                    500.0 if name == "p52" else 449.0,
                    table=True,
                )
            )
        if name == "mac-mag":
            views.append(
                shot(
                    "pads",
                    list(np.array(plug) + [0, -1.63, 0]),
                    [1.0, -0.65, 0.38],
                    6.58,
                    "plug:tip",
                )
            )
        elif name == "mac-usb":
            views.append(shot("pads", [1.867, 0, z], [-1.0, -0.399, 0.59], 9.33, "computer:inlet"))
    elif name == "pods":
        from milli_living.earbud_design import FACE, OUT, PLANE, SHORT, make

        kit = make()
        key = PLANE.copy()
        tip = key + OUT * 14.337
        poses = {"bud": (key, FACE)}
        for body in ("tip", "tab_A", "tab_B"):
            poses[body] = (tip, FACE)
        frame = "tip:latch tab_A:* tab_B:*"
        alltip = "tip:* tab_A:* tab_B:*"
        front = OUT + 0.57 * SHORT + [0.24, 0, 0]
        back = -OUT - 0.6 * SHORT
        tab = tip + 2.601 * SHORT - 0.557 * OUT
        views = [
            shot("full", [0, 0, 0], [-0.083, -1.0, 0.148], 44.5, roll=-14),
            shot("front", [0, 0, 0], [0.0, -1.0, 0.0], 44.0, "bud:*"),
            shot("side", [0, 0, 0], [1.0, -0.03, 0.11], 44.0, "bud:*"),
            shot("vent", [0, 0, 0], [-0.15, 0.889, 0.327], 44.0, "bud:*", roll=19),
            shot("face", key.tolist(), front.tolist(), 12.17, "bud:*", roll=-15),
            shot("nozzle", key.tolist(), front.tolist(), 11.73, "bud:nozzle", roll=-15),
            shot("guide", key.tolist(), front.tolist(), 11.73, "bud:nozzle", hits=True, roll=-15),
            shot(
                "hook",
                (key - 0.441 * OUT + SHORT * 2.71).tolist(),
                (0.289 * OUT + SHORT).tolist(),
                5.39,
                "bud:nozzle",
            ),
            shot("skirt", (tip + 2.18 * OUT).tolist(), back.tolist(), 20.231, alltip, roll=-21),
            shot("ring", tip.tolist(), back.tolist(), 12.73, frame, roll=-21),
            shot("clips", tip.tolist(), back.tolist(), 12.73, frame, hits=True, roll=-21),
            shot("tooth", tab.tolist(), (-SHORT - 0.49 * OUT).tolist(), 3.54, "tab_A:*"),
            shot(
                "under",
                (tip + 2.18 * OUT).tolist(),
                (OUT - 0.914 * SHORT).tolist(),
                20.9,
                alltip,
                roll=-15,
            ),
        ]
        for j in range(4):
            fit(kit, poses, views[j], poses if not j else ("bud",))
    else:
        raise KeyError(name)
    if name in ("mac-mag", "mac-usb", "p52", "x230"):
        fit(kit, poses, views[0], ("computer", "plug"))
        byname = {v["name"]: v for v in views}
        for primary, secondary, body, zone in [
            ("socket", "guide", "computer", "inlet"),
            ("tip", "shell", "plug", "tip"),
        ]:
            a = byname[primary]
            fit(kit, poses, a, (body,), 1.22, zone)
            byname[secondary].update(center=a["center"], span=a["span"])
    return kit, poses, views


def fit(kit, poses, view, bodies, margin=1.127, zone=None):
    """Pad to the actual projected silhouette, including the raised display."""
    z = np.asarray(view["eye"], dtype=float)
    z /= np.linalg.norm(z)
    x = np.cross([0, 0, 1.0], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    a = np.deg2rad(view["roll"])
    basis = np.column_stack([x * np.cos(a) + y * np.sin(a), -x * np.sin(a) + y * np.cos(a), z])
    vs = []
    for s in kit.surfaces:
        if s.body not in bodies or (zone and s.zone != zone):
            continue
        t, R = poses[s.body]
        vs.append((s.vertices @ R.T + t) @ basis)
    points = np.vstack(vs)
    start, end = points.min(0), points.max(0)
    view["center"] = ((start + end) * 0.5 @ basis.T).tolist()
    view["span"] = float(max((end - start)[:2] * [1.0, 4 / 3]) * margin)


def shot(name, center, eye, span, select="", *, hits=False, table=False, roll=0):
    return dict(
        name=name,
        center=center,
        eye=eye,
        span=span,
        select=select.split(),
        layer="contact" if hits else "surface",
        table=table,
        roll=roll,
    )


def write(name, out):
    import trimesh
    from milli_living.product_palette import MATERIALS

    kit, poses, views = reference(name)
    dest = out / name
    dest.mkdir(exist_ok=True, parents=True)
    stats = {}
    for layer, seq in [("surface", kit.surfaces), ("contact", kit.solids)]:
        arrays = {}
        parts = []
        scene = trimesh.Scene()
        for i, s in enumerate(seq):
            material = s.material if layer == "surface" else "gauge"
            v, f = (s.vertices, s.faces) if layer == "surface" else s.render()
            t, R = poses[s.body]
            w = v @ R.T + t
            arrays["v" + str(i)] = w.astype(np.float32)
            arrays["f" + str(i)] = f.astype(np.int32)
            model = trimesh.Trimesh(w, f, process=False)
            if not model.is_volume or model.area_faces.min() <= 1.0e-13:
                raise ValueError(f"invalid volume in {name}/{s.body}/{s.label}")
            length = model.edges_unique_length
            shape = s.kind if layer == "contact" else "triangles"
            count = len(f)
            parts.append(
                dict(
                    body=s.body,
                    zone=s.zone,
                    label=s.label,
                    material=material,
                    smooth=float(s.smooth) if layer == "surface" else 0.0,
                    triangles=count,
                    shape=shape,
                    bounds=model.bounds.tolist(),
                    edge_mm=np.percentile(length, [0, 50, 95, 100]).tolist(),
                )
            )
            c, r, m, _ = MATERIALS[material]
            rgb = list(bytes.fromhex(c)) + [255]
            model.visual = trimesh.visual.TextureVisuals(
                material=trimesh.visual.material.PBRMaterial(
                    name=material, baseColorFactor=rgb, metallicFactor=m, roughnessFactor=r
                )
            )
            model.apply_scale(0.001)
            model.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2.0, [1, 0, 0]))
            label = s.body + "/" + s.label
            scene.add_geometry(model, node_name=label, geom_name=label)
        np.savez_compressed(dest / (layer + ".npz"), **arrays)
        path = dest / (layer + ".glb")
        path.write_bytes(trimesh.exchange.gltf.export_glb(scene, include_normals=True))
        stats[layer] = parts
    manifest = dict(
        model=name,
        dimensions_mm=kit.dims,
        origin="z_up_mm",
        poses={k: [list(t), R.tolist()] for k, (t, R) in poses.items()},
        views=views,
        parts=stats,
    )
    (dest / "manifest.json").write_text(
        json.dumps(manifest, indent=1, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf8"
    )
    print(name, {k: sum(q["triangles"] for q in v) for k, v in stats.items()}, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("names", nargs="+")
    args = parser.parse_args()
    folder = args.output.resolve()
    with milli_sim.session():
        for name in args.names:
            write(name, folder)


if __name__ == "__main__":
    main()
