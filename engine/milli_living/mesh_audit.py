"""Visual robot/scene and non-neighbour robot/robot checks at command boundaries.

Robot surfaces are selected by the renderer group, independent of the contact mask.
Mesh coordinates, point witnesses and distances are in millimetres. The scene
test is directional: robot surface inside a scene solid. Open scene surfaces
provide crossing evidence without a fictitious volume. Both a self crossing
and a transverse open-surface crossing invalidate the trajectory.

A positive scene witness comes from a closed indexed surface or an analytic
scene primitive. Where a task only provides a procedural Blender drawing,
the installed scene shapes are used and their origin is recorded per hit.
No props are made solid by taking their convex hull. Adjacent and welded
robot bodies and opposing jaws are left to the dedicated physical checks.
"""

import ctypes as ct
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations, product
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from engine.runtime_paths import native_name

from .collision import LIMIT_MM

_BLOCK_BYTES = 128 * 1024 * 1024
_HERE = Path(__file__).resolve().parent
_MESH = int(mj.mjtGeom.mjGEOM_MESH)
_BOX = int(mj.mjtGeom.mjGEOM_BOX)


@lru_cache(maxsize=1)
def _native():
    path = _HERE.parent / "results" / "native" / native_name("mesh_audit")
    try:
        lib = ct.CDLL(str(path))
        for symbol in ("mesh_create", "mesh_free", "mesh_add", "mesh_check"):
            getattr(lib, symbol)
    except (OSError, AttributeError) as exc:
        build = (
            "install.cmd --rebuild" if path.suffix == ".dll" else "bash install.sh --physics-only"
        )
        raise RuntimeError(f"Missing or incompatible visual observer {path}. Run {build}.") from exc
    p, i = ct.c_void_p, ct.c_int
    lib.mesh_create.argtypes = []
    lib.mesh_create.restype = p
    lib.mesh_free.argtypes = [p]
    lib.mesh_free.restype = None
    lib.mesh_add.argtypes = [p, i, p, p, p, i]
    lib.mesh_add.restype = i
    lib.mesh_check.argtypes = [p, i, p, p, i, p, ct.c_double, p]
    lib.mesh_check.restype = i
    return lib


@dataclass
class _Part:
    body: int
    name: str
    source: str
    geom: int = -1
    open_surface: bool = False


def _compiled(m, g):
    if m.geom_type[g] == _BOX:
        points = np.array(list(product((-1, 1), repeat=3))) * (m.geom_size[g] * 1000)
        faces = np.array(
            [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]
        )
        return points, faces[:, [0, 1, 2, 0, 2, 3]].reshape(-1, 3)
    if m.geom_type[g] != _MESH:
        raise ValueError("Unexpected visual geometry type")
    mesh = m.geom_dataid[g]
    v, f = m.mesh_vertadr[mesh], m.mesh_faceadr[mesh]
    return (
        m.mesh_vert[v : v + m.mesh_vertnum[mesh]].astype(float) * 1000,
        m.mesh_face[f : f + m.mesh_facenum[mesh]],
    )


def _art(scene):
    """Use the same object-local arrays as render.py and the indexed asset loaders."""
    if hasattr(scene, "kit"):
        for obj in scene.kit.surfaces:
            yield obj.body, obj.label, obj.vertices, obj.faces
    category = getattr(scene, "category", None)
    if category == "lockbox":
        with np.load(_HERE / "lock_assets/details.npz", allow_pickle=False) as parts:
            for key, body in (
                ("Chest", "box"),
                ("Lid", "box/lid"),
                ("Latch_upper", "box/lid"),
                ("Latch_lower", "box/leaf"),
                ("Key-round", "bow"),
            ):
                yield body, key, parts[key + "_v"], parts[key + "_f"]
    elif category == "ear_tip":
        from .ear_section import CENTER

        with np.load(_HERE / "ear_assets/housing.npz", allow_pickle=False) as parts:
            for key in ("front", "back"):
                yield "earpiece", key, parts[key] - CENTER, parts[key + "_f"]
    elif category == "bottle":
        with np.load(_HERE / "bottle_assets/shell.npz", allow_pickle=False) as parts:
            yield "bottle", "PET", parts["v"], parts["f"]
    elif category == "yellow_leaf":
        from .canopy import blade_surface, surfaces

        for k, (_, _, grid) in enumerate(surfaces(scene.side, scene.pattern)):
            grid = blade_surface(grid)
            n, w = grid.shape[:2]
            starts = np.arange(n * w).reshape(n, w)[:-1, :-1].reshape(-1, 1)
            faces = (starts + [0, w, w + 1, 0, w + 1, 1]).reshape(-1, 3)
            yield f"leaf{k}/blade", "lamina", grid.reshape(-1, 3), faces


def _closed(f, n):
    # An unmatched indexed edge, seam or nonmanifold face cannot define
    # interior parity reliably. Keep that surface in the crossing report.
    if len(f) % 2:
        return False
    a = f.astype(np.int64)
    b = a[:, [1, 2, 0]]
    edge = np.sort((np.minimum(a, b) * n + np.maximum(a, b)).ravel())
    return np.array_equal(edge[::2], edge[1::2]) and not np.any(edge[1:-1:2] == edge[2::2])


def _inventory(lib, ctx, m, scene, arms):
    roots = {m.body_rootid[a.link] for a in arms}
    roots.update(m.body_rootid[b] for b in m.cam_bodyid if b)
    roots.discard(0)
    robot = np.isin(m.body_rootid[m.geom_bodyid], list(roots))
    parts = []

    def append(b, label, source, g=-1, mesh=None):
        name = m.body(b).name + "/" + label
        part = _Part(int(b), name, source, int(g))
        if mesh is not None:
            vertices, faces = mesh
            v = np.ascontiguousarray(vertices, dtype=np.float64)
            f = np.asarray(faces)
            if (
                v.ndim != 2
                or f.ndim != 2
                or v.shape[1] != 3
                or f.shape[1] != 3
                or f.dtype.kind not in "iu"
                or len(f) == 0
                or len(f) > np.iinfo(np.int32).max // 3
                or len(v) > np.iinfo(np.int32).max
                or np.min(f) < 0
                or np.max(f) >= len(v)
                or not np.isfinite(v).all()
            ):
                raise ValueError(f"Invalid visual mesh {name}")
            f = np.ascontiguousarray(f, dtype=np.int32)
            if source != "robot":
                part.open_surface = not _closed(f, len(v))
            status = lib.mesh_add(ctx, _MESH, None, v.ctypes.data, f.ctypes.data, len(f))
        else:
            typ = int(m.geom_type[g])
            if not 2 <= typ <= _BOX:
                raise ValueError(f"Unsupported scene shape {typ} at {name}")
            size = np.ascontiguousarray(m.geom_size[g] * 1000, dtype=np.float64)
            status = lib.mesh_add(ctx, typ, size.ctypes.data, None, None, 0)
        if status:
            raise RuntimeError(f"Failed to build triangle index for {name}")
        parts.append(part)

    def label(g):
        return (
            m.geom(g).name
            or (m.mesh(m.geom_dataid[g]).name if m.geom_type[g] == _MESH else "")
            or f"geom-{g}"
        )

    for g in np.flatnonzero(robot & (m.geom_group == 2)):
        append(m.geom_bodyid[g], label(g), "robot", g, _compiled(m, g))
    nr = len(parts)
    if not nr:
        raise ValueError("Missing robot visual geometry")
    represented = set()
    for body, label0, v, f in _art(scene):
        b = m.body(body).id
        append(b, label0, "cad", mesh=(v, f))
        represented.add(b)
    for g in np.flatnonzero(~robot & ((m.geom_contype != 0) | (m.geom_conaffinity != 0))):
        b = int(m.geom_bodyid[g])
        if b in represented:
            continue
        if m.geom_type[g] == _MESH:
            append(b, label(g), "scene_mesh", g, _compiled(m, g))
        else:
            append(b, label(g), "primitive", g)
    return nr, parts


def _pairs(m, parts, nr, arms):
    weld = m.body_weldid
    parent = weld[m.body_parentid]
    bodies = [int(weld[p.body]) for p in parts]
    excluded = set(map(int, m.exclude_signature))
    jaws = {tuple(sorted(int(weld[b]) for b in arm.pads)) for arm in arms}
    pairs = []
    kinds = []
    for i, j in combinations(range(nr), 2):
        a, b = sorted((bodies[i], bodies[j]))
        if a == b or parent[b] == a or (a, b) in jaws:
            continue
        pairs.append((i, j, 1, 0))
        kinds.append("excluded" if (a << 16) + b in excluded else "self")
    for i in range(nr):
        for j in range(nr, len(parts)):
            pairs.append((i, j, int(parts[j].open_surface), int(not bodies[i] and not bodies[j])))
            kinds.append("scene")
    return np.asarray(pairs, dtype=np.int32).reshape(-1, 4), kinds


def _poses(m, parts, q):
    d = mj.MjData(m)
    index = np.array([p.body for p in parts])
    offset = np.zeros((len(parts), 3))
    axes = np.tile(np.eye(3), (len(parts), 1, 1))
    ids = np.array([p.geom for p in parts])
    mask = ids >= 0
    offset[mask] = m.geom_pos[ids[mask]] * 1000
    axes[mask] = Rotation.from_quat(np.roll(m.geom_quat[ids[mask]], -1, axis=1)).as_matrix()
    pos = np.empty((len(q), len(index), 3))
    rot = np.empty((*pos.shape, 3))
    for h, state in enumerate(q):
        d.qpos[:] = state
        mj.mj_kinematics(m, d)
        A = d.xmat[index].reshape(-1, 3, 3)
        pos[h] = d.xpos[index] * 1000 + np.einsum("ijk,ik->ij", A, offset)
        rot[h] = A @ axes
    if not np.isfinite(pos).all() or not np.isfinite(rot).all():
        raise FloatingPointError("Nonfinite geometry transform")
    return pos, rot


def audit_meshes(m, scene, arms, states, hz, limit_mm=LIMIT_MM):
    """Check all supplied poses, including the initial state, without changing MjData.

    Only above-limit scene depths contribute to max_depth_mm. The numerical
    subdivision tolerance is 1e-6 mm at threshold, 0.01 mm when improving
    a confirmed violation. A crossing has no inferred depth. In these events
    depth_mm is a zero placeholder. Use crossing and open_surface instead.
    first_frame gives the onset, while frame identifies the reported witness.
    """
    frames = len(states)
    if frames == 0 or not np.isfinite(hz) or hz <= 0 or not np.isfinite(limit_mm) or limit_mm < 0:
        raise ValueError("Invalid visual audit trajectory")
    lib = _native()
    ctx = lib.mesh_create()
    if not ctx:
        raise MemoryError("Could not allocate visual observer")
    try:
        nr, parts = _inventory(lib, ctx, m, scene, arms)
        pairs, kinds = _pairs(m, parts, nr, arms)
        # A batch holds the qpos copy, 3 position and 9 rotation doubles
        # per part and pose. Keep only one result row per pair. The native
        # observer preserves a first crossing and a running depth witness.
        size = max(1, _BLOCK_BYTES // (8 * (12 * len(parts) + m.nq)))
        out = np.zeros((len(pairs), 6), dtype=np.float64)
        for start in range(0, frames, size):
            q = np.asarray(states[start : start + size], dtype=np.float64)
            if q.ndim != 2 or q.shape[1] != m.nq or not np.isfinite(q).all():
                raise ValueError("Invalid visual audit trajectory")
            pos, rot = _poses(m, parts, q)
            previous = out[:, 0].copy()
            if lib.mesh_check(
                ctx,
                len(q),
                pos.ctypes.data,
                rot.ctypes.data,
                len(pairs),
                pairs.ctypes.data,
                limit_mm,
                out.ctypes.data,
            ):
                raise RuntimeError(
                    f"Visual geometry audit failed at frames {start}–{start + len(q) - 1}"
                )
            # The current chunk's local coordinates are needed only for
            # newly observed or improved witnesses.
            for k in np.flatnonzero(out[:, 0] != previous):
                j = pairs[k, 1]
                h = int(out[k, 1])
                out[k, 2:5] = pos[h, j] + rot[h, j] @ out[k, 2:5]
                out[k, 1] += start
                if previous[k] == 0:
                    out[k, 5] += start
            del pos, rot, q
    finally:
        lib.mesh_free(ctx)
    hits = []
    for k in np.flatnonzero(out[:, 0]):
        i, j, _, _ = pairs[k]
        depth, h, x, y, z, first = out[k]
        h = int(h)
        a, b = parts[i], parts[j]
        kind = kinds[k]
        hits.append(
            dict(
                pair=[a.name, b.name],
                kind=kind,
                source=b.source,
                frame=h,
                time_s=h / float(hz),
                first_frame=int(first),
                world_mm=[float(x), float(y), float(z)],
                fixed=[bool(m.body_weldid[p.body] == 0) for p in (a, b)],
                depth_mm=max(0.0, float(depth)),
                crossing=bool(depth < 0),
                open_surface=b.open_surface,
                violation=bool(depth < 0 or depth > limit_mm),
            )
        )
    hits.sort(key=lambda e: e["first_frame"])
    violation = next((e for e in hits if e["violation"]), None)
    return dict(
        valid=violation is None,
        frames=frames,
        hz=float(hz),
        limit_mm=float(limit_mm),
        max_depth_mm=max((e["depth_mm"] for e in hits), default=0.0),
        violation=violation,
        hits=hits,
        robot_parts=nr,
        scene_parts=len(parts) - nr,
        open_surfaces=sum(p.open_surface for p in parts),
        open_crossings=sum(h["open_surface"] and h["crossing"] for h in hits),
    )
