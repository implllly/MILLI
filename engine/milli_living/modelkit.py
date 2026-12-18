"""Parametric product meshes in millimetres and degrees.

Indexed triangles describe appearance. Separate convex solids describe contacts.
"""

from dataclasses import dataclass, field

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from shapely.geometry import Polygon

I = np.eye(3)


def rot(axis, angle):
    return Rotation.from_euler(axis, angle, degrees=True).as_matrix()


# Axial parts grow along local X. Looking from +X, the section is in the YZ plane.
UP = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])
FRONT = rot("z", 90)


def ellipse(w, h=None, n=96, exponent=1.0):
    a = np.arange(n) * (2 * np.pi / n)
    q = np.stack([np.cos(a), np.sin(a)], axis=-1)
    return np.sign(q) * np.abs(q) ** exponent * np.array([w, h if h is not None else w]) * 0.5


def rounded(w, h, r, n=12):
    """Rounded rectangle in CCW order, with exact tangent endpoints."""
    if min(w, h) <= 0 or r < 0 or r > min(w, h) * 0.5 + 1.0e-8:
        raise ValueError((w, h, r))
    if r == 0:
        return np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]) * [w / 2, h / 2]
    points = []
    for i, p in enumerate([[1, 1], [-1, 1], [-1, -1], [1, -1]]):
        a = np.linspace(i * np.pi / 2, (i + 1) * np.pi / 2, n + 1)
        points.extend(
            (np.array(p) * np.maximum([w / 2 - r, h / 2 - r], 0))
            + r * np.stack([np.cos(a), np.sin(a)], axis=-1)
        )
    q = np.array(points)
    return q[np.linalg.norm(q - np.roll(q, 1, axis=0), axis=1) > 1.0e-8]


def xyz(u, curve):
    return np.column_stack((np.broadcast_to(u, len(curve)), curve))


def orient(data, origin=(0.0, 0.0, 0.0), R=I):
    v, f = data
    return v @ np.asarray(R).T + origin, f


def joined(items):
    verts = []
    faces = []
    j = 0
    for v, f in items:
        verts.append(v)
        faces.append(f + j)
        j += len(v)
    return np.vstack(verts), np.vstack(faces)


def loft(rings, closed=False):
    """Connect non-repeated rings. Fill planar convex ends unless closed."""
    grid = np.asarray(rings, dtype=float)
    m, n, d = grid.shape
    if m < 2 or n < 3 or d != 3:
        raise ValueError("need contour rings")
    v = grid.reshape(-1, 3)
    a = np.arange(m * n if closed else (m - 1) * n).reshape(-1, n)
    b = np.roll(a, -1, axis=1)
    c = (b + n) % (m * n)
    e = (a + n) % (m * n)
    f = np.stack([a, b, c, a, c, e], axis=-1).reshape(-1, 3)
    if not closed:
        k = np.arange(n)
        l = (k + 1) % n
        u = np.full(n, m * n)
        f = np.concatenate(
            [
                f,
                np.stack([u, l, k], axis=1),
                np.stack([u + 1, k + (m - 1) * n, l + (m - 1) * n], axis=1),
            ]
        )
        v = np.vstack([v, grid[0].mean(0), grid[-1].mean(0)])
    return v, f


def turn(profile, n=96, closed=False):
    circle = ellipse(2, n=n)
    return loft([xyz(u, circle * r) for u, r in profile], closed)


def bezel(profile, n=12, closed=True):
    return loft([xyz(x, rounded(w, h, r, n)) for x, w, h, r in profile], closed)


def slab(dim, edge=0.0, bevel=0.0, n=8):
    w, h, d = dim
    if min(dim) <= 0:
        raise ValueError(dim)
    if not edge:
        bevel = 0
    if not bevel:
        p = rounded(w, h, edge, n)
        return orient(loft([xyz(-d / 2, p), xyz(d / 2, p)]), R=UP)
    bevel = min(bevel, d * 0.49, edge * 0.96)

    def arc(sign, t):
        a = t * np.pi / 2
        q = bevel * (1.0 - np.cos(a))
        return xyz(
            sign * (d / 2 - bevel + bevel * np.sin(a)), rounded(w - 2 * q, h - 2 * q, edge - q, n)
        )

    return orient(
        loft([arc(-1, t) for t in [1, 0.67, 0.33, 0]] + [arc(1, t) for t in [0, 0.33, 0.67, 1]]),
        R=UP,
    )


def extrusion(outline, depth, holes=()):
    """Cut right through a plate. Holes stay empty at every axial station."""
    import trimesh

    pg = Polygon(outline, holes=holes)
    if not pg.is_valid:
        raise ValueError("self-intersection or overlapping holes")
    q = trimesh.creation.extrude_polygon(pg, depth, engine="earcut")
    return q.vertices.copy() - [0, 0, depth / 2], q.faces.copy()


def logtube(points, radius, n=12, loop=False):
    points = np.asarray(points, float)
    tangent = np.roll(points, -1, axis=0) - np.roll(points, 1, axis=0)
    if not loop:
        tangent[0] = points[1] - points[0]
        tangent[-1] = points[-1] - points[-2]
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    j = np.argmin(abs(tangent[0]))
    ax = np.eye(3)[j]
    c = ellipse(2 * radius, n=n)
    rows = []
    for p, t in zip(points, tangent, strict=True):
        ax = ax - t * (t @ ax)
        ax = ax / np.linalg.norm(ax)
        rows.append(p + c @ np.stack([ax, np.cross(t, ax)]))
    return loft(rows, closed=loop)


def hull(points):
    poly = ConvexHull(points)
    vi, indices = np.unique(poly.simplices, return_inverse=True)
    f = indices.reshape(-1, 3)
    v = np.asarray(points)[vi]
    a, b, c = v[f].transpose(1, 0, 2)
    rev = np.sum(np.cross(b - a, c - a) * poly.equations[:, :3], axis=1) < 0
    f[rev] = f[rev, ::-1]
    return v, f


@dataclass
class Surface:
    body: str
    label: str
    material: str
    vertices: np.ndarray
    faces: np.ndarray
    zone: str
    smooth: float = 33.0


@dataclass
class Solid:
    body: str
    label: str
    kind: str
    p: np.ndarray
    R: np.ndarray
    size: np.ndarray
    zone: str
    mu: float

    def render(self):
        if self.kind == "box":
            data = slab(self.size)
        elif self.kind == "cylinder":
            r, h = self.size
            data = turn([(-h * 0.5, r), (h * 0.5, r)], 64)
        else:
            data = hull(self.size)
        return orient(data, self.p, self.R)


@dataclass
class Kit:
    product: str
    surfaces: list = field(default_factory=list)
    solids: list = field(default_factory=list)
    dims: dict = field(default_factory=dict)

    def part(self, body, label, material, data, p=(0.0, 0.0, 0.0), R=I, zone="", smooth=33.0):
        v, f = orient(data, p, R)
        self.surfaces.append(Surface(body, label, material, v, f, zone, smooth))

    def box(self, body, label, p, size, R=I, zone="", mu=0.46):
        self.solids.append(
            Solid(body, label, "box", np.asarray(p), R, np.asarray(size), zone, mu)
        )

    def cylinder(self, body, label, p, r, length, R=I, zone="", mu=0.37):
        self.solids.append(
            Solid(body, label, "cylinder", np.asarray(p), R, np.array([r, length]), zone, mu)
        )

    def convex(self, body, label, points, zone="", mu=0.4):
        p = np.mean(points, axis=0)
        self.solids.append(Solid(body, label, "mesh", p, I, points - p, zone, mu))

    def walls(self, body, label, slices, zone, mu=0.35):
        """Disjoint convex sectors keep bores open in MuJoCo's narrow phase."""
        cells = np.asarray(slices)
        for i in range(cells.shape[1]):
            points = cells[:, [i, (i + 1) % cells.shape[1]]].reshape(-1, 3)
            self.convex(body, f"{label}/{i}", points, zone, mu)

    def draw(self, path):
        """Write render-only arrays for the isolated RGB interpreter."""
        parts = {}
        result = []
        for i, s in enumerate(self.surfaces):
            parts[f"v{i}"] = s.vertices.astype(np.float32)
            parts[f"f{i}"] = s.faces.astype(np.int32)
            result.append([s.body, s.label, s.material, bool(s.smooth)])
        np.savez(path, **parts)
        return result
