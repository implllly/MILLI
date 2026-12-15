"""Render the PCB surface without covering a hole or moving any original vertices."""

from collections import Counter
import numpy as np
from scipy.spatial import Delaunay


def surface(v, ends):
    # A collinear midpoint on the long cutout restores a missing constrained edge.
    # This adds no material and cannot change the dimensions of the board.
    np.testing.assert_allclose(v[60:62], [[66.04, 40.386], [66.04, 51.816]], atol=1e-10, rtol=0.0)
    w = np.vstack([v[:61], (v[60] + v[61]) * 0.5, v[61:]])
    end = ends + 1
    loops = np.split(np.arange(len(w)), end[:-1])
    allowed = set()
    target = 0.0
    for loop in loops:
        aft = np.roll(loop, -1)
        a, b = w[loop], w[aft]
        target += 0.5 * np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])
        allowed.update(zip(loop, aft))
    assert len(allowed) == len(w)
    mesh = Delaunay(w)
    if len(mesh.coplanar):
        raise ArithmeticError('degenerate constraints')
    triangles = mesh.simplices
    # Walk into the material to the *left* of each oriented edge. All hole
    # loops wind clockwise, the outer perimeter winds counterclockwise.
    sides = {}
    for j, (a, b, c) in enumerate(triangles):
        sides[a, b] = sides[b, c] = sides[c, a] = j
    if not allowed.issubset(sides.keys()):
        raise ArithmeticError('missing outline segment')
    todo = [sides[x] for x in allowed]
    kept = np.zeros(len(triangles), bool)
    while todo:
        k = todo.pop()
        if kept[k]:
            continue
        kept[k] = True
        a, b, c = triangles[k]
        for x, y in ((a, b), (b, c), (c, a)):
            if (x, y) in allowed:
                continue
            if (y, x) in allowed or (y, x) not in sides:
                raise ArithmeticError('surface leak')
            if not kept[sides[y, x]]:
                todo.append(sides[y, x])
    f = triangles[kept]
    # Euler characteristic, exact oriented border, triangle direction and net area.
    assert len(f) == len(w) + 2 * (len(loops) - 1) - 2 and len(np.unique(f)) == len(w)
    hits = Counter(zip(f.ravel(), np.roll(f, -1, axis=1).ravel()))
    assert max(hits.values()) == 1 and {(x, y) for x, y in hits if (y, x) not in hits} == allowed
    a, b, c = w[f].transpose(1, 0, 2)
    p, q = b - a, c - a
    area = (p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]) * 0.5
    if area.min() <= 1.0e-10 or abs(area.sum() - target) > 1.0e-8:
        raise ArithmeticError('incorrect PCB topology')
    info = dict(
        holes=len(loops) - 1,
        boundary_edges=len(allowed),
        area_mm2=float(area.sum()),
        min_area_mm2=float(area.min()),
    )
    return w, f.astype(np.uint32), end, info
