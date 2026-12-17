"""OpenEarable 2.0.1 CAD with a separate two-lip sleeve. See ear_assets."""

from math import cos, pi, sin
from pathlib import Path

import numpy as np
from artkit import disc, frame, group, lathe, mesh, paint, slab, wire
from ear_section import AXES, CENTER, ORIGIN, SKIRT
from mathutils import Matrix


def _oval(p, k, rx, ry, z, h):
    n = 72
    rim = [(rx * cos(a), ry * sin(a)) for a in np.arange(n) * 2 * pi / n]
    v = [(x, y, z + t) for t in (-h * 0.5, h * 0.5) for x, y in rim]
    faces = [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n))]
    faces.extend((j, (j + 1) % n, (j + 1) % n + n, n + j) for j in range(n))
    mesh(p, k, v, faces, smooth=27.0)


def build():
    paint("ear white", "eeede9", 0.24, grain=0.008, scale=0.085, coat=0.34)
    paint("ear back", "d7d7cf", 0.31, grain=0.009, scale=0.11, coat=0.18)
    paint("filter dark", "171c1c", 0.41, 0.12)
    paint("filter thread", "717675", 0.41, 0.72)
    paint("ear rubber", "484f52", 0.43, grain=0.018, scale=0.089, glass=0.129, ior=1.42)
    paint("ear bore", "393f41", 0.51, grain=0.013, scale=0.094)
    paint("ear brass", "ad8755", 0.31, 0.89)
    p = frame("earpiece")
    with np.load(
        Path(__file__).with_name("ear_assets") / "housing.npz", allow_pickle=False
    ) as data:
        for name, k in (("front", "ear white"), ("back", "ear back")):
            mesh(p, k, data[name] - CENTER, data[name + "_f"], smooth=37.0)
    # Mesh disc on the outlet, as in figure 5 of the assembly instructions.
    face = group(p, "Outlet", ORIGIN - CENTER, Matrix(AXES).to_quaternion())
    _oval(face, "filter dark", 2.77, 1.82, -0.071, 0.081)
    for j in (0, 1):
        rx, ry = (2.64, 1.72) if j else (1.72, 2.64)
        for y in np.arange(-ry + 0.06, ry, 0.175):
            x = rx * np.sqrt(1.0 - (y / ry) ** 2)
            pts = [
                (s * x, y, -0.026 + 0.011 * j) if j else (y, s * x, -0.026 + 0.011 * j)
                for s in (-1, 1)
            ]
            wire(face, "filter thread", pts, 0.019, soft=False, segments=2)
    slab(p, "filter dark", (0.0, 8.32, 4.85), (10.32, 9.84, 2.46), 1.61, 0.49)
    for side in (-1, 1):
        disc(p, "ear brass", (3.9 * side, -14.1, 4.69), 0.91, 0.66, 0.08, (90, 0, 0))
    cap = frame("sleeve")
    lathe(cap, "ear rubber", (0.0, 0.0, 0.0), SKIRT, n=108)
    # The two actual catching surfaces follow the separate compliant links.
    for s in (-1, 1):
        profile = [
            (s * x, z)
            for x, z in [(3.96, 0.02), (3.99, 1.98), (3.365, 1.98), (3.365, 0.66), (3.83, 0.02)]
        ]
        vs = [(x, y, z) for y in (-1.08, 1.08) for x, z in profile]
        faces = [tuple(range(5)), tuple(range(9, 4, -1))]
        faces.extend((j, 5 + j, 5 + (j + 1) % 5, (j + 1) % 5) for j in range(5))
        if s < 0:
            faces = [tuple(reversed(f)) for f in faces]
        mesh(frame(f"skirt/{s}"), "ear bore", vs, faces, edge=0.044, smooth=25.0)
        slab(cap, "ear bore", (0.0, s * 3.19, 1.93), (4.26, 1.51, 3.84), 0.72, 0.2)
