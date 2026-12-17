"""Millimetre furniture stock, eased through-bores and hardware for the lock scenes."""

import mapbox_earcut
import numpy as np

from .modelkit import UP, I, ellipse, extrusion, orient, rot, rounded, slab, turn

WOOD = "furniture"
BRASS = "hinge_brass"


def timber(k, body, tag, pos, size, mat, *, r=0.85, bevel=0.39, contact=True, R=I, mu=0.54):
    """A milled rectangular part. Edges are in the indexed mesh and survive a GLB export."""
    r = min(r, min(size[:2]) * 0.48)
    k.part(body, tag, mat, slab(size, r, min(r * 0.93, bevel), 6), pos, R, WOOD)
    if contact:
        k.box(body, tag, pos, size, R, WOOD, mu)


def bored(width, height, depth, holes, *, edge=1.15, bevel=0.53, taper=0.0):
    """A plate normal to +X. Keep circular bores empty through both rounded end faces.

    With taper=1 each end mitres inward by the thickness of the board.
    Hole locations are local YZ coordinates, given as (Y, Z, radius, subdivisions).
    """
    v, faces = slab((width, height, depth), edge, bevel, 7)
    count = (len(v) - 2) // 8
    assert count * 8 == len(v) - 2
    v = v[:-2].copy()
    # X and Y here are in the section plane. Let the long edges of the end
    # stock meet at a real mitre rather than drawing a dark line on the front.
    if taper:
        v[:, 0] *= 1 - 2 * taper * (v[:, 2] + depth / 2) / width
    charts = [v]
    fs = [faces[: -2 * count]]
    offset = len(v)
    holes_at = []
    for y, z, r, n in holes:
        path = ellipse(2 * r, n=n) + [y, z]
        holes_at.append((offset, n))
        for x in (-depth / 2, depth / 2):
            charts.append(np.column_stack([path, np.full(n, x)]))
        i = offset + np.arange(n)
        j = np.roll(i, -1)
        fs.append(np.stack([i, j + n, j, i, i + n, j + n], axis=1).reshape(-1, 3))
        offset += 2 * n
    vert = np.vstack(charts)
    for side in range(2):
        loops = [np.arange(count) + side * 7 * count] + [
            np.arange(n) + start + side * n for start, n in holes_at
        ]
        ids = np.concatenate(loops)
        bounds = np.cumsum([len(idx) for idx in loops], dtype=np.uint32)
        cap = mapbox_earcut.triangulate_float64(
            np.ascontiguousarray(vert[ids, :2]), bounds
        ).reshape(-1, 3)
        fs.append(ids[cap] if side else ids[cap][:, ::-1])
    return orient((vert, np.vstack(fs)), R=UP.T)


def key_panel(k, tag, y0, z0, w, h, x0, thick, mat, radius, *, taper=0.0):
    mid = x0 + thick / 2
    shape = bored(w, h, thick, [(-y0, -z0, radius, 96)], edge=1.43, bevel=0.53, taper=taper)
    k.part("lock", tag, mat, shape, [mid, y0, z0], zone=WOOD)
    # The bore is never capped by a collision box.
    a, b = y0 - w / 2, y0 + w / 2
    lo, hi = z0 - h / 2, z0 + h / 2
    R = radius
    for j, (u, v, s, t) in enumerate(
        [(a, -R, lo, hi), (R, b, lo, hi), (-R, R, lo, -R), (-R, R, R, hi)]
    ):
        k.box(
            "lock",
            tag + " " + str(j),
            (mid, (u + v) / 2, (s + t) / 2),
            (thick, v - u, t - s),
            zone=WOOD,
        )


def flat_head(k, body, tag, p, R, scale=1, angle=0, metal=BRASS):
    """Countersunk fastener with a cut slot, not a printed line."""
    r = 2.03 * scale
    flank = turn([(-0.58 * scale, r * 0.68), (-0.032 * scale, r * 0.985), (0.01 * scale, r)], 36)
    outline = ellipse(2 * r, n=36)
    slit = rounded(3.84 * scale, 0.57 * scale, 0.22 * scale, 4)
    cap = extrusion(outline, 0.24 * scale, [slit])
    Q = R @ rot("x", angle)
    k.part(body, tag, metal, flank, p, Q, WOOD)
    k.part(body, tag + " crown", metal, cap, np.array(p) + Q[:, 0] * 0.13 * scale, Q @ UP.T, WOOD)
    k.part(
        body,
        tag + " slot",
        "slot_shadow",
        extrusion(slit, 0.01 * scale),
        np.array(p) + Q[:, 0] * 0.017 * scale,
        Q @ UP.T,
        WOOD,
    )


def pivot(k, base, moving, center, ax, span, rad, tag, metal=BRASS):
    """Five knuckles, polished pin and peened ends. Each leaf rotates on its own link."""
    center = np.asarray(center)
    for j in range(5):
        t = (-2 + j) * span / 5.0
        half = span / 10 - 0.063
        profile = [
            (-half, rad - 0.18),
            (-half + 0.15, rad),
            (half - 0.15, rad),
            (half, rad - 0.18),
            (half, rad * 0.59),
            (-half, rad * 0.59),
        ]
        k.part(
            base if j % 2 == 0 else moving,
            tag + " knuckle " + str(j),
            metal,
            turn(profile, 40, True),
            center + ax[:, 0] * t,
            ax,
            WOOD,
        )
    k.part(
        base,
        tag + " pin",
        "pin_steel",
        turn([(-span / 2 - 0.08, rad * 0.564), (span / 2 + 0.08, rad * 0.564)], 32),
        center,
        ax,
        WOOD,
    )
    for side in [-1, 1]:
        tip = turn(
            [(0.0, rad * 0.92), (0.28, rad * 0.945), (0.47, rad * 0.84), (0.65, rad * 0.54)], 36
        )
        k.part(
            base,
            tag + " cap " + str(side),
            metal,
            tip,
            center + ax[:, 0] * (span / 2 + 0.018) * side,
            ax @ rot("y", 90 - 90 * side),
            WOOD,
        )


def casket_hinge(k, x, z, y, i):
    name = "box hinge " + str(i)
    pivot(k, "lock", "lid", [x, y, z], rot("z", 90), 33.0, 2.14, name)
    for hand, link in [(-1, "lock"), (1, "lid")]:
        offset = hand * 0.71
        face = rot("y", 90 * hand)
        blank = bored(
            10.89,
            32.65,
            0.82,
            [(0, 0, 1.18, 24), (0, -10.3, 1.18, 24), (0, 10.3, 1.18, 24)],
            edge=0.69,
            bevel=0.15,
        )
        # Local YZ plane is mapped to XY, with the screw axes pointed inward.
        k.part(link, name + " leaf", BRASS, blank, [x - 7.86, y, z + offset], UP, WOOD)
        for j in range(3):
            q = [x - 7.86, y + (j - 1) * 10.3, z + hand * 0.30]
            flat_head(k, link, name + " screw " + str(j), q, face, 0.82, 26 + 61 * j + 17 * i)
        for t in [0, -2, 2] if hand < 0 else [-1, 1]:
            timber(
                k,
                link,
                name + " neck " + str(t),
                (x - 2.46, y + t * 6.6, z + hand * 0.77),
                (1.52, 6.39, 0.81),
                BRASS,
                r=0.19,
                bevel=0.077,
                contact=False,
            )


def cupboard_hinge(k, x, y, z, i):
    name = "door hinge " + str(i)
    pivot(k, "cabinet", "lock", [x, y, z], UP, 45.2, 2.32, name)
    for hand, link in [(-1, "lock"), (1, "cabinet")]:
        offset = hand * 0.95
        leaf = bored(
            10.86, 44.96, 1.20, [(0.0, dz, 1.34, 28) for dz in [-15, 0, 15]], edge=0.83, bevel=0.15
        )
        k.part(link, name + " leaf", BRASS, leaf, [x + offset, y + 8.25, z], zone=WOOD)
        for j in range(3):
            flat_head(
                k,
                link,
                name + " screw " + str(j),
                [x + hand * 0.35, y + 8.25, z + (j - 1) * 15],
                I if hand < 0 else rot("y", 180),
                1.0,
                15 + 39 * j - 13 * i,
            )
        for t in [0, -2, 2] if hand > 0 else [-1, 1]:
            timber(
                k,
                link,
                name + " neck " + str(t),
                (x + hand * 0.995, y + 2.66, z + t * 9.04),
                (1.12, 1.73, 8.8),
                BRASS,
                r=0.19,
                bevel=0.07,
                contact=False,
            )


def inset(k, body, tag, pos, width, height, border, thick, r, mat, R=I):
    outer = rounded(width, height, r, 10)
    hole = rounded(width - 2 * border, height - 2 * border, max(0.14, r - border), 10)
    k.part(body, tag, mat, extrusion(outer, thick, [hole]), pos, R, WOOD)
