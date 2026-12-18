"""Rasterize the actual indexed triangles. Requires numpy, numba and Pillow.

    python tools/product_wire.py path/to/models jotter
No edge decimation or display subdivision. Hidden edges are removed by depth.
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from numba import njit
from PIL import Image
from product_regions import details, selected


@njit(cache=True)
def draw(v, faces, zbuf, img, base, line, ss):
    h, w = zbuf.shape
    for k in range(len(faces)):
        a, b, c = faces[k, 0], faces[k, 1], faces[k, 2]
        ax, ay, az = v[a, 0], v[a, 1], v[a, 2]
        bx, by, bz = v[b, 0], v[b, 1], v[b, 2]
        cx, cy, cz = v[c, 0], v[c, 1], v[c, 2]
        x0 = max(0, math.ceil(min(ax, bx, cx)))
        x1 = min(w - 1, math.floor(max(ax, bx, cx)))
        y0 = max(0, math.ceil(min(ay, by, cy)))
        y1 = min(h - 1, math.floor(max(ay, by, cy)))
        if x0 > x1 or y0 > y1:
            continue
        ux, uy, uz = bx - ax, by - ay, bz - az
        vx, vy, vz = cx - ax, cy - ay, cz - az
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        if nz >= -1.0e-7:
            continue
        l = math.sqrt(nx * nx + ny * ny + nz * nz)
        # Screen-space Y points down and the z buffer towards the observer.
        light = max(0.0, (0.43 * nx + 0.65 * ny - 0.629 * nz) / l)
        shade = 0.55 + 0.48 * light + 0.09 * (1.0 + nz / l)
        ma = 1.0 / max(1.0e-20, math.sqrt((cx - bx) ** 2 + (cy - by) ** 2))
        mb = 1.0 / max(1.0e-20, math.sqrt(vx * vx + vy * vy))
        mc = 1.0 / max(1.0e-20, math.sqrt(ux * ux + uy * uy))
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                B = vx * (y - ay) - vy * (x - ax)
                C = uy * (x - ax) - ux * (y - ay)
                A = -nz - B - C
                if min(A, B, C) < -1.0e-6:
                    continue
                depth = -(A * az + B * bz + C * cz) / nz
                if zbuf[y, x] > depth:
                    continue
                zbuf[y, x] = depth
                edge = min(A * ma, B * mb, C * mc)
                fac = min(max(0.0, 0.5 + edge - ss * 0.365), 1.0)
                for j in range(3):
                    img[y, x, j] = min(255.0, base[j] * shade * fac + (1 - fac) * line[j])


def project(direction, roll):
    z = np.array(direction, dtype=float)
    z /= np.linalg.norm(z)
    x = np.cross([0.0, 0.0, 1.0], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    a = np.deg2rad(roll)
    return np.column_stack([x * np.cos(a) + y * np.sin(a), x * np.sin(a) - y * np.cos(a), z])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", type=Path)
    parser.add_argument("names", nargs="+")
    parser.add_argument("--views", nargs="+")
    parser.add_argument("--size", type=int, default=1400)
    parser.add_argument("--ss", type=int, default=2)
    args = parser.parse_args()
    for name in args.names:
        folder = args.models / name
        info = json.loads((folder / "manifest.json").read_text(encoding="utf8"))
        for layer in ["surface", "contact"]:
            with np.load(folder / (layer + ".npz")) as file:
                cache = {}
                for view in info["views"] + details(info):
                    if layer != view["layer"] or args.views and view["name"] not in args.views:
                        continue
                    ss = args.ss
                    w, h = args.size * ss, args.size * ss * 3 // 4
                    zbuf = np.full((h, w), -np.inf, dtype=np.float32)
                    img = np.empty((h, w, 3), dtype=np.uint8)
                    img[:] = [242, 245, 244]
                    P = project(view["eye"], view["roll"])
                    nfaces = 0
                    for i, part in enumerate(info["parts"][layer]):
                        if not selected(part, view):
                            continue
                        if i not in cache:
                            cache[i] = (file["v" + str(i)], file["f" + str(i)])
                        p, f = cache[i]
                        v = ((p - np.array(view["center"])) @ P) * (w / view["span"]) + [
                            w / 2,
                            h / 2,
                            0,
                        ]
                        if (
                            v[:, 0].min() > w
                            or v[:, 0].max() < 0
                            or v[:, 1].min() > h
                            or v[:, 1].max() < 0
                        ):
                            continue
                        if layer == "contact":
                            base, line = [255, 201, 127], [91, 47, 17]
                        elif part["material"] == "usb_gold":
                            base, line = [249, 216, 141], [74, 56, 22]
                        elif part["zone"] in (
                            "tip",
                            "inlet",
                            "latch",
                            "flange",
                            "nozzle",
                            "interface",
                            "point",
                            "pin",
                            "contact",
                            "flank",
                            "coupling",
                            "teeth",
                            "hook",
                            "spring",
                            "clip",
                            "gold",
                            "detent",
                        ):
                            base, line = [129, 211, 198], [6, 49, 58]
                        else:
                            base, line = [184, 210, 230], [13, 45, 67]
                        draw(v, f, zbuf, img, np.array(base), np.array(line), ss)
                        nfaces += len(f)
                    if not np.any(np.isfinite(zbuf)):
                        raise ValueError("empty view: " + view["name"])
                    a = img.reshape(h // ss, ss, w // ss, ss, 3).sum(
                        axis=(1, 3), dtype=np.uint16
                    ) // (ss * ss)
                    Image.fromarray(a.astype(np.uint8)).save(folder / (view["name"] + "-wire.png"))
                    print(name, view["name"], nfaces, flush=True)


if __name__ == "__main__":
    main()
