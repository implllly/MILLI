"""Furniture cutting coordinates for both Cycles and glTF. Coordinates are millimetres.

Both source scans run along U and cover a metre. End grains use the transverse
face of the stock. UVs belong to triangle corners to keep sharp seams at cuts.
"""

from zlib import crc32

import numpy as np

SCANS = {
    "walnut": ("american_walnut_veneer", (0.664, 0.287, 0.154), 0.289, 0.37),
    "walnut_end": ("american_walnut_veneer", (0.403, 0.177, 0.088), 0.345, 0.39),
    "white_oak": ("oak_veneer_05", (0.932, 0.842, 0.697), 0.357, 0.55),
    "oak_panel": ("oak_veneer_05", (0.986, 0.918, 0.79), 0.382, 0.53),
    "oak_edge": ("oak_veneer_05", (0.764, 0.615, 0.449), 0.461, 0.81),
}


def veneer(name, material, vertices, faces):
    v = np.asarray(vertices, dtype=float)[np.asarray(faces, dtype=int)]
    normal = abs(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]))
    plane = np.argmax(normal, axis=1)[:, None]
    x, y, z = np.moveaxis(v, -1, 0)
    side = plane == 1
    top = plane == 2
    end = plane == 0
    seed = crc32(name.encode("utf-8"))
    shift = [31 + (seed % 716), 47 + (seed // 521) % 607]
    # Select adjacent regions of the same board above and below the kerf.
    if name.startswith(("casket ", "back shoulder", "matched cover", "cover land")):
        shift = [121.0, 397.0]
        u = np.where(
            end,
            np.where(x < 94.0, y + 129.0, 439.828 + 129 - y),
            np.where(y > 0.0, 258.0 + x - 2.172, 697.828 + 184.0 - x),
        )
        b = z
        a = np.where(top, y + 132, u)
        b = np.where(top, x + 164, b)
    elif name in (
        "latch stile",
        "hinge stile",
        "floating field",
        "hinge side outer",
        "hinge side inner",
        "mortised stile",
        "outer stile",
        "back -1",
        "back 1",
    ):
        # Running up the sides, with continuous grain on the exposed end strip.
        a = np.where(top, x, z)
        b = np.where(side, x, y)
        if name.startswith("hinge side"):
            shift = [520.0, 178.0]
        if name in ["mortised stile", "outer stile"]:
            shift = [245.0, 439.0]
    elif name == "panel bead":
        # Rails and stiles meet at the mitred corner of the profiled bead.
        vertical = (abs(y.mean(axis=1) + 123.894) - 98.38 > abs(z.mean(axis=1) + 5.13) - 82.56)[
            :, None
        ]
        a = np.where(vertical, z, y)
        b = np.where(vertical, np.where(side, x, y), np.where(top, x, z))
    elif name == "tray divider 0":
        a = np.where(end, y, x)
        b = np.where(top, y, z)
    else:
        a = np.where(side, x, y)
        b = np.where(top, x, z)
    return np.stack([a + shift[0], b + shift[1]], axis=-1).astype("f") * 0.001


def planar(v, f):
    """Large planes should keep the same normal right up to the mill round."""
    tri = np.asarray(v)[np.asarray(f)]
    norm = np.abs(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]))
    sizes = np.linalg.norm(norm, axis=1)
    return (norm.max(axis=1) >= sizes * 0.9999994) & (sizes > 0.06)


def indexed(label, mat, v, f, smooth=33):
    """Index by vertex, corner normal and face UV without bridging cut edges.

    MSH and glTF use one UV/normal per index. The source triangles keep their
    topology, while these drawing indices split at UV and shading discontinuities.
    Texture images and returned UVs use the upper left as origin.
    """
    f = np.asarray(f, dtype=np.int32)
    v = np.asarray(v, dtype=np.float64)
    tri = v[f]
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1.0e-18)
    ids = f.ravel()
    cn = np.repeat(normal, 3, axis=0)
    if smooth:
        # The true angle at each corner avoids weighting a long fan based
        # on the arbitrary number of diagonals across a board.
        a, b = (np.roll(tri, s, axis=1) - tri for s in (1, -1))
        angle = np.arctan2(np.linalg.norm(np.cross(a, b), axis=2), (a * b).sum(axis=2)).ravel()
        first = np.r_[0, np.bincount(ids, minlength=len(v)).cumsum()]
        order = np.argsort(ids, kind="stable")
        counts = np.diff(first)[ids]
        out = np.zeros_like(cn)
        limit = np.cos(np.deg2rad(smooth))
        for j in range(int(counts.max())):
            here = np.flatnonzero(counts > j)
            there = order[first[ids[here]] + j]
            weight = np.where((cn[here] * cn[there]).sum(axis=1) >= limit, angle[there], 0.0)
            out[here] += cn[there] * weight[:, None]
        good = np.linalg.norm(out, axis=1) > 1e-14
        if (
            mat in SCANS
            or mat in ("oat_suede", "suede_welt", "oat_thread")
            or label.startswith(("catch ", "2100 "))
        ):
            good &= ~planar(v, f).repeat(3)
        cn[good] = out[good] / np.linalg.norm(out[good], axis=1, keepdims=True)
    uv = None
    key = np.column_stack([ids, np.rint(cn * 1e6)]).astype(np.int64)
    if mat in SCANS:
        uv = veneer(label, mat, v, f).reshape(-1, 2)
        uv[:, 1] = 1.0 - uv[:, 1]
        key = np.column_stack([key, uv.view(np.int32)])
    _, keep, draw = np.unique(key, axis=0, return_index=True, return_inverse=True)
    return (
        v[ids[keep]],
        draw.reshape(f.shape).astype("i"),
        cn[keep],
        None if uv is None else uv[keep],
    )
