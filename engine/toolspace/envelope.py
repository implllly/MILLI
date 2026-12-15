"""Check rendered finger triangles throughout the specified Cartesian path, in millimetres.

A joint command, timing, compliance, and movable lead are intentionally not inferred.
Each triangle is linearly extruded between key poses. Every static fixture has an
enclosing oriented box, with analytic radial support for cylinders. A positive separating-axis
gap per prism/box pair is a conservative distance lower bound. The minimum over
the whole pass is reported, capped at four millimetres. A nonpositive value is a
request for inspection and need not prove intersection for a non-box obstacle.
"""

import hashlib
from pathlib import Path
import numpy as np
import mujoco as mj
from usbbay.components import ROBOT

CAP = 4.0
STL = np.dtype([('normal', '<f4', (3,)), ('triangle', '<f4', (3, 3)), ('color', '<u2')])


def hash_data(data):
    return hashlib.sha256(data).hexdigest()


def mesh(m, d, finger, arm, indices=None):
    """Use the exact triangle sources consumed by Cycles, before shading and modifiers."""
    if arm == 'ac':
        filename = Path('assets/acone/meshes') / (finger + '.STL')
        b = filename.read_bytes()
        count = int.from_bytes(b[80:84], 'little')
        assert len(b) == 84 + count * 50
        raw = np.frombuffer(b, STL, offset=84, count=count)['triangle'].astype(float) * 1e3
        vertices, ix = np.unique(raw.reshape(-1, 3), axis=0, return_inverse=True)
        world = vertices @ d.body(finger).xmat.reshape(3, 3).T + d.body(finger).xpos * 1000.0
        return world, ix.reshape(-1, 3), hash_data(b)
    pts = []
    tri = []
    idx = 0
    if indices is None:
        indices = np.flatnonzero((m.geom_group == 2) & (m.geom_bodyid == m.body(finger).id))
    for i in indices:
        assert m.geom_type[i] == mj.mjtGeom.mjGEOM_MESH
        v = m.geom_dataid[i]
        j = m.mesh_vertadr[v]
        k = m.mesh_faceadr[v]
        q = m.mesh_vert[j : j + m.mesh_vertnum[v]].astype(float) * 1.0e3
        t = m.mesh_face[k : k + m.mesh_facenum[v]]
        pts.append(q @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i] * 1.0e3)
        tri.append(t + idx)
        idx += len(q)
    v = np.vstack(pts)
    f = np.vstack(tri)
    assert 0 <= f.min() and f.max() < len(v)
    local = (v - d.body(finger).xpos * 1000.0) @ d.body(finger).xmat.reshape(3, 3)
    return v, f, hash_data(np.round(local * 1.0e6).astype('<i8').tobytes() + f.astype('<i4').tobytes())


def prism_bounds(points, step, half, cylinder=None):
    """Exact separating axes of a swept triangle (possibly flat) and an axis aligned box."""
    edges = np.roll(points, -1, axis=1) - points
    n = len(edges)
    v = np.broadcast_to(step, (n, 1, 3))
    e = np.concatenate([edges, v], axis=1)
    eye = np.eye(3)
    sides = np.cross(edges, v)
    face = np.cross(edges[:, 0], edges[:, 1])
    edge_cross = np.cross(e[:, :, None, :], eye).reshape(n, 12, 3)
    axes = np.concatenate([np.broadcast_to(eye, (n, 3, 3)), face[:, None, :], sides, edge_cross], axis=1)
    if cylinder is not None:
        # Additional radial witnesses include projections oblique to the end planes.
        # The support function of the *circle*, not the encasing square, is used below.
        a = np.pi * np.arange(48) / 48.0
        circle = np.c_[np.cos(a), np.sin(a), np.zeros(len(a))]
        axes = np.concatenate([axes, np.broadcast_to(circle, (n, len(a), 3))], axis=1)
    norm = np.linalg.norm(axes, axis=2)
    axes /= np.maximum(norm, 1.0e-11)[:, :, None]
    projected = axes @ points.transpose(0, 2, 1)
    increment = axes @ step
    if cylinder is None:
        rad = abs(axes) @ half
    else:
        r, half_height = cylinder
        rad = r * np.hypot(axes[:, :, 0], axes[:, :, 1]) + half_height * abs(axes[:, :, 2])
    pos = projected.min(axis=2) + np.minimum(increment, 0.0) - rad
    neg = -projected.max(axis=2) - np.maximum(increment, 0.0) - rad
    result = np.maximum(pos, neg)
    result[norm < 1.0e-11] = -np.inf
    return result.max(axis=1)


def obstacles(m, d, fixed):
    rotation = d.geom_xmat[fixed].reshape(-1, 3, 3)
    boxes = m.geom_aabb[fixed] * 1000.0
    half = boxes[:, 3:]
    centre = d.geom_xpos[fixed] * 1000.0 + np.einsum('kij,kj->ki', rotation, boxes[:, :3])
    extents = np.einsum('kij,kj->ki', abs(rotation), half)
    return centre, rotation, half, extents


def sweep(m, blade, segments, offset, fixture, fixed):
    vertices, faces, digest = blade
    middle, rotation, half, extent = fixture
    lower = vertices.min(0)
    upper = vertices.max(0)
    pairs = 0
    critical = dict(bound_mm=CAP, segment=None, obstacle=None)
    cache = {}
    for k, (a, b) in enumerate(zip(segments, segments[1:])):
        start, end = offset[a], offset[b]
        lo = lower + np.minimum(start, end)
        hi = upper + np.maximum(start, end)
        sep = np.maximum(lo - middle - extent, middle - extent - hi).max(axis=1)
        for j in np.flatnonzero(sep < CAP):
            if int(j) not in cache:
                local = (vertices - middle[j]) @ rotation[j]
                tri = local[faces]
                cache[int(j)] = local, tri.min(axis=1), tri.max(axis=1)
            local, mins, maxs = cache[int(j)]
            x, y = start @ rotation[j], end @ rotation[j]
            low = mins + np.minimum(x, y)
            high = maxs + np.maximum(x, y)
            near = np.flatnonzero(((low < half[j] + CAP) & (high > -half[j] - CAP)).all(axis=1))
            pairs += len(near)
            if not len(near):
                continue
            g = int(fixed[j])
            cylinder = None
            if m.geom_type[g] == mj.mjtGeom.mjGEOM_CYLINDER:
                cylinder = m.geom_size[g, :2] * 1e3
                np.testing.assert_allclose(m.geom_aabb[g, :3], 0.0, atol=1.0e-10)
                np.testing.assert_allclose(half[j], cylinder[[0, 0, 1]], atol=1.0e-8)
            gap = prism_bounds(local[faces[near]] + x, y - x, half[j], cylinder)
            i = int(np.argmin(gap))
            value = float(gap[i])
            if value < critical['bound_mm']:
                g = int(fixed[j])
                critical = dict(
                    bound_mm=value,
                    segment=k,
                    begin=a,
                    end=b,
                    obstacle=m.geom(g).name,
                    type=int(m.geom_type[g]),
                    face=int(near[i]),
                )
    critical.update(evaluated=int(pairs), triangles=len(faces), mesh=digest)
    return critical


def visible(v, poses, path, fingers, arm):
    m, d = v.m, mj.MjData(v.m)
    fixed = np.flatnonzero(
        (m.body_weldid[m.geom_bodyid] == 0) & (m.geom_contype != 0) & (m.geom_contype != ROBOT)
    )
    # Full FK check on the corresponding authored poses. A prismatic jaw moves linearly in the gap.
    d.qpos[:] = poses[0]
    mj.mj_forward(m, d)
    fixture = obstacles(m, d, fixed)
    positions = np.zeros((len(poses), len(fingers), 3))
    attitudes = np.zeros((len(poses), len(fingers), 3, 3))
    for i, q in enumerate(poses):
        d.qpos[:] = q
        mj.mj_kinematics(m, d)
        for j, f in enumerate(fingers):
            positions[i, j] = d.body(f).xpos * 1e3
            attitudes[i, j] = d.body(f).xmat.reshape(3, 3)
    d.qpos[:] = poses[0]
    mj.mj_forward(m, d)
    angular = float(abs(attitudes - attitudes[:1]).max())
    assert angular < 1.0e-6, angular
    coords = np.c_[path.points * 1e3, path.gaps]
    changes = np.flatnonzero(abs(np.diff(coords, n=2, axis=0)).max(1) > 1.0e-7) + 1
    endpoints = sorted(set([0, *map(int, changes), len(poses) - 1] + list(map(int, path.keys))))
    assert len(endpoints) <= 15 and len(endpoints) >= 8
    data = {}
    for j, f in enumerate(fingers):
        offsets = positions[:, j] - positions[0, j]
        jaw = offsets - (path.points - path.points[0]) * 1e3
        i = np.argmin(path.gaps)
        axis = jaw[i] / (0.5 * (path.gaps[i] - path.gaps[0]))
        assert abs(np.linalg.norm(axis) - 1.0) < 1.0e-5
        linear = (path.points - path.points[0]) * 1.0e3 + 0.5 * (path.gaps - path.gaps[0])[
            :, None
        ] * axis
        tolerance = float(np.linalg.norm(linear - offsets, axis=1).max())
        assert tolerance < 2.0e-4, tolerance
        solid = mesh(m, d, f, arm)
        report = sweep(m, solid, endpoints, linear, fixture, fixed)
        report['fk_mm'] = tolerance
        report['axis'] = axis.tolist()
        data[f] = report
    return dict(
        segments=len(endpoints) - 1,
        rotation_change=angular,
        obstacles=len(fixed),
        finger=data,
        surface_lower_bound_mm=min(i['bound_mm'] for i in data.values()),
    )
