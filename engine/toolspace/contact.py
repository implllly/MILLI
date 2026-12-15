"""Distal collision shapes derived from the same mesh as the camera view."""

from dataclasses import dataclass, replace
from functools import lru_cache
import hashlib
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
from ethernet.mechanics import node, mm
from ethernet.arms import Robot, compile_root
from openports.scene import carrier, ARM_MASK, Single
from usbbay.components import ROBOT
from precisionheader.tool import triangles, STANDARD


def clip(poly, axis, cutoff, sign):
    """Convex polygon clipped at sign * coordinate <= sign * cutoff."""
    if not len(poly):
        return []
    result = []
    a = poly[-1]
    s = (a[axis] - cutoff) * sign
    for b in poly:
        t = (b[axis] - cutoff) * sign
        if (s <= 0.0) != (t <= 0.0):
            result.append(a + (b - a) * (s / (s - t)))
        if t <= 0.0:
            result.append(b)
        s, a = t, b
    return result


def hull(triangles, planes):
    mask = np.ones(len(triangles), bool)
    for j, x, sign in planes:
        mask &= np.min((triangles[:, :, j] - x) * sign, axis=1) <= 1.0e-10
    corners = []
    for t in triangles[mask]:
        v = t
        for j, x, sign in planes:
            v = clip(v, j, x, sign)
        if len(v) > 2:
            corners.extend(v)
    if len(corners) < 4:
        return None
    pts = np.unique(np.round(corners, 6), axis=0)
    if len(pts) < 4 or np.ptp(pts, axis=0).min() < 0.012:
        return None
    h = ConvexHull(pts)
    if h.volume < 0.004:
        return None
    return pts[h.vertices]


@dataclass(frozen=True)
class Extra:
    link: str
    label: str
    local: np.ndarray
    grip: bool
    bounds: dict


@lru_cache(maxsize=1)
def registered_hulls():
    """Finger-local vertices and pad heights from the v1.1.0 Linux x86-64 models, in mm."""
    data = Path(__file__).with_name('finger_hulls_v1.json').read_bytes()
    if hashlib.sha256(data).hexdigest() != 'ff7af2fca18749b65a8803495ba210b643dad2338ba6b0dece1aa0ae99826aab':
        raise ValueError('Registered finger hull data changed')
    return json.loads(data)


def registered_hull(arm, label, live, bottom):
    # World-to-finger transformations differ by a few ulps across CPU types.
    # Verify the live mesh first, then use the same inputs for both the physics
    # and the contract. No rounding or tolerance is applied to model signatures.
    ref = registered_hulls()[arm][label]
    points = np.asarray(ref['vertices'], dtype=np.float64)
    height = ref['lower_pad_mm']
    if (points.shape != live.shape or not np.isfinite(live).all()
            or not np.isfinite(bottom) or abs(height - bottom) > 1e-10
            or np.max(np.abs(points - live)) > 1e-10):
        raise ValueError(f'{arm} contact mesh differs from the registered geometry: {label}')
    return points, height


def registered_bounds(arm, label, live):
    # Clipping on a plane may serialize its zero as either +0.0 or -0.0.
    # Require exact numeric equality at the hull's native resolution, then
    # preserve the v1.1.0 sign in the serialized calibration record.
    expected = registered_hulls()[arm][label]['aabb']
    if not np.array_equal(live, expected):
        raise ValueError(f'{arm} bounds differ from the registered geometry: {label}')
    return [row.copy() for row in expected]


@lru_cache(maxsize=3)
def surfaces(arm):
    doc, spec, home = carrier(arm, 25.0e-6)
    m = compile_root(doc)
    r = Robot(arm, m, spec, home)
    d = mj.MjData(m)
    d.qpos[:] = r.joints(home, STANDARD)
    mj.mj_forward(m, d)
    frame = d.xmat[r.wrist].reshape(3, 3) @ r.fixed.T
    center = r.xyz(d)
    result = []
    for f in spec.fingers:
        b = d.body(f)
        v = (triangles(m, d, f, arm) - center) @ frame
        if arm == 'panda':
            # White moulding finger_0 already has a mesh collision body. Refine only the separate rubber piece.
            rigid = m.mesh('finger_0').id
            assert np.any((m.geom_bodyid == b.id) & (m.geom_dataid == rigid) & (m.geom_contype == ROBOT))
            count = m.mesh_facenum[m.mesh('finger_1').id]
            ids = m.geom_dataid[(m.geom_bodyid == b.id) & (m.geom_group == 2)]
            assert list(ids) == [rigid, m.mesh('finger_1').id]
            v = v[-count:]
        sign = np.sign((b.xpos * 1.0e3 - center) @ frame[:, 1])
        assert sign != 0.0
        boxes = []
        indexes = []
        for n in r.pads:
            if m.geom_bodyid[n] != b.id or m.geom_type[n] != 6:
                continue
            q = (d.geom_xpos[n] * 1.0e3 - center) @ frame
            radius = np.abs(frame.T @ d.geom_xmat[n].reshape(3, 3)) @ (m.geom_size[n] * 1e3)
            indexes.append(int(n))
            boxes.append(np.array([q - radius, q + radius]))
        zmin = min(x[0, 2] for x in boxes)
        chosen = [(x, i) for x, i in zip(boxes, indexes) if x[0, 2] < zmin + 0.05 or arm == 'panda']
        lo = np.min([pair[0][0] for pair in chosen], axis=0)
        hi = np.max([pair[0][1] for pair in chosen], axis=0)
        removed = [m.geom(i).name for x, i in chosen]
        bottom = float(lo[2])
        # Replace the distal proxy, don't leave two coplanar faces in the solver.
        # The two transverse grooves in the Panda rubber sole demand four separate lobes.
        if arm == 'panda':
            assert len(chosen) == 5
            mid = (lo[2] + hi[2]) / 2.0 - 0.50
            cuts = [
                (f'rubber{i}{j}', [(0, 0, a), (2, mid, b)], True)
                for i, a in enumerate((-1, 1))
                for j, b in enumerate((-1, 1))
            ]
        else:
            assert len(chosen) == 1
            shoulder = 9.0 if arm == 'piper' else 16.0
            cuts = [('sole', [(2, shoulder, 1)], True)]
            if arm == 'piper':
                # Material outside the manufacturer's rectangular load-bearing width
                # is guarded separately. This remains a conservative credit region.
                cuts[0][1].extend([(0, lo[0], -1), (0, hi[0], 1)])
                cuts.extend(
                    [
                        ('edge0', [(2, shoulder, 1), (0, hi[0], -1)], False),
                        ('edge1', [(2, shoulder, 1), (0, lo[0], 1)], False),
                    ]
                )
            z = np.linspace(shoulder, hi[2], 4)
            cuts.extend(
                (f'back{i}', [(2, a, -1), (2, b, 1)], False) for i, (a, b) in enumerate(zip(z, z[1:]))
            )
        for tag, planes, grip in cuts:
            shape = hull(v, planes)
            if shape is None:
                continue
            world = shape @ frame.T + center
            local = (world - b.xpos * 1000.0) @ b.xmat.reshape(3, 3)
            label = 'detail_' + f + '_' + tag
            local, pad_bottom = registered_hull(arm, label, local, bottom)
            inner = float((sign * shape[:, 1]).min() - STANDARD / 2)
            rec = dict(
                replaces=removed,
                role='distal' if grip else 'sidewall',
                aabb=registered_bounds(arm, label, [shape.min(0), shape.max(0)]),
                inner_mm=inner,
                vertices=len(shape),
                lower_pad_mm=pad_bottom,
                source_triangles=len(v),
                sha256=hashlib.sha256(local.astype('<f8').tobytes()).hexdigest(),
            )
            result.append(Extra(f, label, local, grip, rec))
    if {p.label for p in result} != set(registered_hulls()[arm]):
        raise ValueError(f'Incomplete {arm} finger hull set')
    return tuple(result)


def extend(doc, arm):
    added = {}
    for patch in surfaces(arm):
        link = doc.find(".//body[@name='%s']" % patch.link)
        for name in patch.bounds['replaces']:
            proxy = link.find(f"geom[@name='{name}']")
            proxy.attrib.update(contype='0', conaffinity='0')
        node(doc.find('asset'), 'mesh', name=patch.label, vertex=mm(patch.local).reshape(-1))
        node(
            link,
            'geom',
            name=patch.label,
            type='mesh',
            mesh=patch.label,
            group=3,
            mass=0.0,
            contype=ROBOT,
            conaffinity=ARM_MASK | ROBOT,
            rgba='0 0 0 0',
            condim=4,
        )
        added[patch.label] = patch.bounds
    return added


class Detailed(Single):
    """Original drivers and drive limits. Express aperture at the closest real gripping surface."""

    def __init__(self, arm, c):
        super().__init__(arm, c)
        offsets = []
        for finger in self.r.spec.fingers:
            patch = [v.bounds['inner_mm'] for v in surfaces(arm) if v.link == finger and v.grip]
            offsets.append(min(patch))
        if abs(offsets[0] - offsets[1]) > 0.005 or max(map(abs, offsets)) > 0.15:
            raise ValueError('recheck independent jaw registration')
        delta = round(sum(offsets), 6) * 1e-3
        base = self.r.spec.bias
        self.calibration = dict(bias_delta_m=delta, old_bias_m=base, changes_mm=offsets)
        self.r.spec = replace(self.r.spec, bias=base + delta)
        self.d.qpos[: self.n + 2] = self.r.joints(self.r.home, 27.0)
        mj.mj_forward(self.m, self.d)

    @staticmethod
    def extra_geometries(doc, arm):
        return extend(doc, arm)

    def pad_groups(self):
        groups = []
        self.original_pads = []
        for f in self.r.spec.fingers:
            tips = [x for x in surfaces(self.arm) if x.link == f and x.grip]
            group = [self.m.geom(t.label).id for t in tips]
            if not group or not set(group).issubset(set(self.r.pads)):
                raise ValueError('shape registration')
            groups.append(group)
            self.original_pads.extend([self.m.geom(n).id for n in tips[0].bounds['replaces']])
        assert not np.any(self.m.geom_contype[self.original_pads])
        return groups


def contract_with_mesh(e, base):
    data = dict(source=base.calibration_sha256, detail=e.a.detail, aperture=e.a.calibration)
    h = hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()
    return replace(base, calibration_sha256=h, calibration_type='open-usb-detail-2')
