"""Calibrate the replaceable tip in the local frame of each opposing finger.

The same 13 mm model as throughhole.mountings is attached with an authored
mounting depth. Bodies are rigid children of the native independent fingers,
never attached to the component. The fingertip features retain their inertia.
"""

from dataclasses import dataclass
from functools import lru_cache
import hashlib
import copy
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from scipy.spatial import ConvexHull
from ethernet.mechanics import xml, mm, node, fmt
from ethernet.arms import Robot, compile_root
from openports.scene import carrier
from throughhole.model import mountings, REACH, PART, TOOL, BUSH, LEDGE, BOARD

# Wrist in the frame of a level tool pointing down. Its two jaws move along y.
AC_FRAME = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
STANDARD = 7.62
MASK = PART | BOARD | BUSH | LEDGE


def triangles(m, d, finger, arm):
    """Full renderer geometry in world coordinates, mm, before edge shading."""
    from pathlib import Path

    b = d.body(finger)
    if arm == 'ac':
        stl = Path('assets/acone/meshes') / (finger + '.STL')
        mesh = stl.read_bytes()
        dtype = np.dtype([('norm', '<f4', (3,)), ('points', '<f4', (3, 3)), ('flags', '<u2')])
        assert len(mesh) == 84 + 50 * int.from_bytes(mesh[80:84], 'little')
        data = np.frombuffer(mesh, dtype=dtype, offset=84)['points'].astype(float)
        return (data @ b.xmat.reshape(3, 3).T + b.xpos) * 1e3
    result = []
    for i in np.flatnonzero((m.geom_group == 2) & (m.geom_bodyid == b.id)):
        assert m.geom_type[i] == 7
        k = m.geom_dataid[i]
        j = m.mesh_vertadr[k]
        n = m.mesh_vertnum[k]
        a = m.mesh_faceadr[k]
        count = m.mesh_facenum[k]
        coords = m.mesh_vert[j : j + n] @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]
        result.append(coords[m.mesh_face[a : a + count]] * 1e3)
    return np.concatenate(result)


def support_height(points):
    """Cast 195 axial rays through the real underside of the tip mounting footprint."""
    x, y = np.meshgrid(np.linspace(-3.5, 3.5, 15), np.linspace(0.8, 2.75, 13))
    u = np.c_[x.ravel(), y.ravel()]
    keep = (points.min(1)[:, :2] < u.max(0)).all(1) & (points.max(1)[:, :2] > u.min(0)).all(1)
    p = points[keep]
    v, w = p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]
    den = v[:, 0] * w[:, 1] - v[:, 1] * w[:, 0]
    ok = abs(den) > 1.0e-12
    p = p[ok]
    v = v[ok]
    w = w[ok]
    den = den[ok]
    q = u[:, None, :] - p[:, 0, :2]
    a = (q[:, :, 0] * w[:, 1] - q[:, :, 1] * w[:, 0]) / den
    b = (q[:, :, 1] * v[:, 0] - q[:, :, 0] * v[:, 1]) / den
    z = p[:, 0, 2] + a * v[:, 2] + b * w[:, 2]
    z[(a < 0.0) | (b < 0.0) | (a + b > 1.0)] = np.inf
    depths = z.min(1)
    depths = depths[np.isfinite(depths)]
    if len(depths) < len(u) * 0.3:
        raise ValueError('no mounting footprint')
    return dict(
        rays=len(u),
        hits=len(depths),
        quantiles=np.quantile(depths, [0.0, 0.25, 0.5, 0.75, 1.0]).round(6).tolist(),
    )


def lower_piece(tri, zcut):
    """Convex guard on the distal shell omitted by the stock finger box.
    Clip source triangles with a plane perpendicular to the finger axis.
    """
    a = tri.reshape(-1, 3)
    b = np.roll(tri, -1, axis=1).reshape(-1, 3)
    cross = (a[:, 2] < zcut) & (b[:, 2] >= zcut)
    q = a[cross]
    t = b[cross] - q
    tips = q + t * ((zcut - q[:, 2]) / t[:, 2])[:, None]
    pts = np.unique(np.round(np.r_[a[a[:, 2] < zcut], tips], 6), axis=0)
    if len(pts) < 4 or np.ptp(pts[:, 2]) < 0.020:
        return None
    hull = ConvexHull(pts)
    return pts[hull.vertices]


@dataclass(frozen=True)
class Finger:
    name: str
    sign: int
    origin: np.ndarray
    axes: np.ndarray
    clipped: np.ndarray | None
    report: dict


@dataclass(frozen=True)
class Profile:
    fingers: tuple
    drop: float
    depth: float
    wrist: np.ndarray
    local: np.ndarray


@lru_cache(maxsize=3)
def measured(arm):
    doc, spec, home = carrier(arm, 25.0e-6)
    m = compile_root(doc)
    robot = Robot(arm, m, spec, home)
    d = mj.MjData(m)
    d.qpos[:] = robot.joints(home, STANDARD)
    mj.mj_forward(m, d)
    R = d.xmat[robot.wrist].reshape(3, 3) @ robot.fixed.T
    middle = robot.xyz(d)
    entries = []
    for name in spec.fingers:
        b = d.body(name)
        origin = (b.xpos * 1e3 - middle) @ R
        axes = R.T @ b.xmat.reshape(3, 3)
        sign = 1 if origin[1] > 0 else -1
        geom = (triangles(m, d, name, arm) - middle) @ R
        rel = geom.copy()
        rel[:, :, 1] = rel[:, :, 1] * sign - STANDARD * 0.5
        area = support_height(rel)
        # Keep the original box, add an independent collision guard only below its lower face.
        pad = []
        for i in robot.pads:
            if m.geom_bodyid[i] != b.id or m.geom_type[i] != 6:
                continue
            v = d.geom_xmat[i].reshape(3, 3).T @ R[:, 2]
            pad.append(
                float((d.geom_xpos[i] * 1e3 - middle) @ R[:, 2] - np.dot(abs(v), m.geom_size[i]) * 1e3)
            )
        if not pad:
            raise ValueError('missing native pad')
        zfloor = min(pad)
        shell = lower_piece(geom, zfloor)
        if shell is not None:
            shell = (shell - origin) @ axes
        report = dict(
            housing=area,
            triangles=len(geom),
            pad_floor_mm=zfloor,
            shell_vertices=0 if shell is None else len(shell),
            visual_floor_mm=float(geom[:, :, 2].min()),
            finger=name,
            source=hashlib.sha256(np.round(rel * 1e6).astype('<i8').tobytes()).hexdigest(),
        )
        entries.append(Finger(name, sign, origin, axes, shell, report))
    assert {e.sign for e in entries} == {-1, 1}
    floor = min(e.report['housing']['quantiles'][1] for e in entries)
    drop = round(max(0.0, -floor - 1.16 - 0.10), 4)
    depth = drop + REACH
    local = np.array(spec.tcp) - depth * 0.001 * robot.fixed.T[:, 2]
    return Profile(tuple(entries), drop, depth, robot.fixed.copy(), local)


def mount_open(doc, arm, c):
    profile = measured(arm)
    # One canonical model, the mounting transformation is specific to each finger.
    template = xml.Element('mujoco')
    for n in ('left_link7', 'left_link8'):
        node(template, 'body', name=n)
    mountings(template, 'L', c)
    for f in profile.fingers:
        i = 0 if f.sign == 1 else 1
        parent = doc.find(".//body[@name='%s']" % f.name)
        blade = copy.deepcopy(template.find(".//body[@name='blade%d']" % i))
        centre = np.array([0.0, f.sign * STANDARD * 0.5, -profile.drop])
        p = (centre - f.origin) @ f.axes
        quat = np.roll(Rotation.from_matrix(f.axes.T).as_quat(), 1)
        blade.set('pos', fmt(mm(p)))
        blade.set('quat', fmt(quat))
        parent.append(blade)
        if f.clipped is not None:
            key = 'distal_guard_' + f.name
            node(doc.find('asset'), 'mesh', name=key, vertex=mm(f.clipped).reshape(-1))
            node(
                parent,
                'geom',
                name=key,
                type='mesh',
                mesh=key,
                contype=TOOL,
                conaffinity=MASK,
                group=3,
                rgba=(0, 0, 0, 0),
                mass=0.0,
                friction=(0.28, 0.0005, 0.00002),
                condim=4,
                solref=(0.00028, 1.0),
                solimp=(0.96, 0.998, 0.000026),
            )
    return profile
