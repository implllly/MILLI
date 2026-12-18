"""Kinematic product inspection. Explicit poses only, no robot or score.

The exported triangle buffers stay rigid under one homogeneous transform per
body. The spring rests on its seat. The two snap tongues can move. The
overlays in the chapter edit identify the CAD fit animation as a pose sweep.
"""

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
from product_photo import SCENE, Matrix, bpy, lens, stage

# product_photo initializes the RGB engine module path before artkit loads.
# isort: split
from artkit import mesh

I = np.eye(3)
ZERO = np.zeros(3)


def smooth(x):
    x = min(1.0, max(0.0, float(x)))
    return x * x * x * (x * (x * 6.0 - 15.0) + 10.0)


def rx(deg):
    c = math.cos(math.radians(deg))
    s = math.sin(math.radians(deg))
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def pose(p=ZERO, R=I):
    return Matrix.Translation(np.array(p, dtype=float) * 0.001) @ Matrix(R).to_4x4()


def shot(target, eye, span, roll=0.0):
    v = dict(center=target, eye=eye, span=span, roll=roll)
    SCENE.camera.matrix_world = lens(v)
    SCENE.camera.data.ortho_scale = span * 0.001


class Assembly:
    def __init__(self, folder, floor):
        self.floor = floor
        self.name = folder.name
        data = json.loads((folder / "manifest.json").read_text(encoding="utf8"))
        self.d = data["dimensions_mm"]
        self.bodies = {}
        self.bounds = {}
        # Objects use one local frame per body. Undo only the exploded pose;
        # do not tessellate, merge vertices or substitute rendering proxies.
        with np.load(folder / "surface.npz") as file:
            for i, s in enumerate(data["parts"]["surface"]):
                body = s["body"]
                t, R = data["poses"][body]
                v = (file["v" + str(i)] - np.asarray(t)) @ np.asarray(R)
                f = file["f" + str(i)]
                obj = mesh(
                    None, "milli/" + s["material"], v, f, smooth=s["smooth"], name=s["label"]
                )
                self.bodies.setdefault(body, []).append(obj)
        floor.hide_render = True
        if self.name in ("mac-mag", "mac-usb", "p52", "x230"):
            floor.hide_render = False
            floor.location.z = (-11.0 - self.d["inlet_height"] - 0.025) * 0.001

    def clear(self):
        for objects in self.bodies.values():
            for obj in objects:
                data = obj.data
                bpy.data.objects.remove(obj, do_unlink=True)
                bpy.data.meshes.remove(data)

    def place(self, body, p=ZERO, R=I):
        T = pose(p, R)
        for obj in self.bodies[body]:
            obj.matrix_world = T

    def move(self, u, mode):
        e = smooth(u)
        if self.name in ("mac-mag", "mac-usb", "p52", "x230"):
            self.socket(u, e)
        elif self.name == "pods":
            self.snap(u, e)
        elif self.name == "jotter":
            self.refill(u, e, mode)
        else:
            self.lock(u, e)

    def socket(self, u, e):
        mac = self.name.startswith("mac-")
        mag = self.name == "mac-mag"
        barrel = self.name == "x230"
        depth = self.d["usable_depth"]
        gap = 11.3 if mac else 14.2
        x = -gap + (depth + gap) * smooth((u - 0.168) / 0.70)
        for body in ("plug", "lead"):
            self.place(body, [x, 0, 0])
        target = x * (0.57 if mac else 0.48) - 3.35
        if u < 0.15:
            target -= 1.22 * (1.0 - smooth(u / 0.15))
        eye = np.array([-0.96 + 0.641 * e, -1.0, 0.493 - 0.264 * e])
        span = (46.4 if mac else 57.4) - (4.1 if mac else 5.3) * e
        if mag:
            span += 6.7
        if barrel:
            span -= 2.82
        shot([target, -0.48, 0.28], eye, span, -4.1 + 5.1 * e)

    def lock(self, u, e):
        d = self.d["shoulder"] - 0.07
        x = -8.5 + (d + 8.5) * smooth((u - 0.03) / 0.603)
        angle = 90.0 * smooth((u - 0.664) / 0.289)
        r = rx(angle)
        self.place("key", [x, 0, 0], r)
        self.place("rotor", ZERO, r)
        mid = -11.42 + 11.94 * smooth((u - 0.161) / 0.618)
        shot(
            [mid, -0.18, 0.5],
            [-0.697 - 0.22 * e, -0.597 - 0.35 * e, 1.02 - 0.59 * e],
            51.1 - 2.4 * e + (4.1 if self.name == "chest" else 0.0),
            -5.0 + 8.0 * e,
        )

    def snap(self, u, e):
        x = 10.51 * (1.0 - smooth((u - 0.105) / 0.794))
        # The diagnostic envelope opens before the flange, closes in the
        # relief. This is an imposed radial motion, not a force model.
        offset = np.interp(x, *self.d["tab_path_mm"])
        Q = np.array(self.d["body_frame"])
        self.place("bud", ZERO, Q)
        self.place("tip", Q @ [x, 0, 0], Q)
        for body, s in (("tab_A", 1.0), ("tab_B", -1.0)):
            self.place(body, Q @ [x, 0, s * offset], Q)
        target = Q @ [x / 2 + 0.887, 0, 0]
        shot(target, [0.21 - e * 0.63, -1.0, 0.24 + 0.12 * e], 32.1 - 6.6 * e, 3.2 + 8.8 * e)

    def refill(self, u, e, mode):
        for o in self.bodies["button_half"]:
            o.hide_render = mode == "load"
        if mode == "load":
            x = 83.2 * (1.0 - smooth((u - 0.08) / 0.836)) + 0.02
            self.place("cartridge", [x, 0, 0])
            self.place("spring", [5.2, 0, 0])
            shot([83.7 + e * 1.8, 0, 0.48], [0.56 - 0.39 * e, -1.0, 0.5], 43.1 + 4.1 * e, -8.1)
        else:
            x = 77.1 - 5.1 * smooth((u - 0.086) / 0.839)
            q = min(0.02, x + 24.45 - 98.1 - 0.018)
            self.place("cartridge", [q, 0, 0])
            self.place("button_half", [x, 0, 0], rx((x - 72.0) * 360.0 / 0.85))
            span = min(1.0, (q + 23.2 - 5.2) / 17.81)
            self.place("spring", [5.2, 0, 0], np.diag([span, 1.0, 1.0]))
            shot([75.29 - 0.51 * e, 0, 0.41], [0.219 - 0.4 * e, -1.0, 0.39], 24.77 + 2.68 * e, -8.1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("names", nargs="+")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--samples", type=int, default=14)
    parser.add_argument("--gpu", action="store_true")
    parser.add_argument("--frames", type=int, default=96)
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--rest", type=float, default=0.51)
    cfg = parser.parse_args()
    floor = stage(cfg)
    SCENE.render.image_settings.file_format = "PNG"
    SCENE.render.image_settings.compression = 9
    SCENE.render.image_settings.color_mode = "RGB"
    SCENE.cycles.max_bounces = 5
    SCENE.render.use_persistent_data = True
    for name in cfg.names:
        s = Assembly(cfg.models / name.split("-couple")[0], floor)
        mode = "load" if name == "jotter" else "join"
        path = cfg.out / name
        path.mkdir(exist_ok=True, parents=True)
        frames = range(cfg.frames) if not cfg.preview else [0, cfg.frames // 2, cfg.frames - 1]
        for i in frames:
            file = path / f"{i:04d}.png"
            if file.is_file() and file.stat().st_size > 8192:
                continue
            start = time.monotonic()
            s.move(i / (cfg.frames - 1), mode)
            SCENE.render.filepath = str(file)
            bpy.ops.render.render(write_still=True)
            elapsed = time.monotonic() - start
            print("MILLI", name, i, file.stat().st_size, f"{elapsed:.2f}", flush=True)
            if cfg.gpu:
                time.sleep(elapsed * cfg.rest)
        s.clear()


if __name__ == "__main__":
    main()
