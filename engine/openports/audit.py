"""Cold mechanical preflight and the same per-MuJoCo-step meter as the AC-One cable cells."""

from runtime_paths import native_name
import ctypes as ct
import itertools
from functools import lru_cache

import mujoco as mj
import numpy as np

from usbbay.qualify import Witness, label, BOARD
from usbbay.components import ROBOT
from .build import LIB


class Meter(Witness):
    def __init__(self, v):
        self.s = v
        m = v.m
        self.code = np.asarray([label(n) for n in v.names], dtype=np.int32)
        for k in np.flatnonzero(m.geom_contype == BOARD):
            if m.body(m.geom_bodyid[k].item()).name == 'target':
                self.code[k] = 90
        for i, group in enumerate(v.grips):
            if not group or not np.all(m.geom_contype[group] == ROBOT):
                raise ValueError('native pad indices changed')
            self.code[group] = 71 + i
        assert set(np.flatnonzero(np.isin(self.code, [71, 72]))) == set(sum(v.grips, []))
        self.back = m.joint('compression').qposadr.item()
        self.formed = getattr(v.c, 'shield', None) == 'formed4'
        self.width = 64 if self.formed else 56
        self.library = LIB / (native_name('shell') if self.formed else native_name('meter'))
        self.fn = getattr(ct.CDLL(str(self.library)), 'formed_witness' if self.formed else 'witness')
        self.fn.argtypes = [ct.c_void_p] * 3 + [ct.c_int, ct.c_void_p, ct.c_int, ct.c_int]
        self.fn.restype = ct.c_int


@lru_cache(maxsize=1)
def native():
    f = ct.CDLL(str(LIB / native_name('range'))).sweep
    P = ct.c_void_p
    N = ct.c_int
    f.argtypes = [P, P, N, P, N, P, P, P]
    f.restype = N
    return f


def drive_space(v, q, gaps):
    """Candidate states only. Never called on live simulation data."""
    if q.shape != (len(gaps), v.n):
        raise ValueError('arm path shape')
    poses = np.tile(v.m.qpos0, (len(q), 1))
    poses[:, : v.n] = q
    poses[:, v.n] = (0.001 * np.asarray(gaps) - v.r.spec.bias) * 0.5
    poses[:, v.n + 1] = v.r.spec.sign * poses[:, v.n]
    return np.ascontiguousarray(poses, dtype=np.float64)


class Guard:
    def __init__(self, v):
        self.v = v
        self.m = m = v.m
        # Fixed geometry excludes moving parts, movable rear stop and all robot volumes.
        robot = np.flatnonzero(m.geom_contype == ROBOT)
        fingers = set(map(int, v.r.pads))
        fixed = np.flatnonzero(
            (m.body_weldid[m.geom_bodyid] == 0) & (m.geom_contype != 0) & (m.geom_contype != ROBOT)
        )
        arm = [i for i in robot if m.body_weldid[m.geom_bodyid[i]] != 0]
        links = [i for i in arm if i not in fingers]
        # Include all dynamic arm hulls against fixtures, also those filtered by the default XML.
        self.groups = {
            'finger': list(itertools.product(sorted(fingers), fixed)),
            'arm': list(itertools.product(links, fixed)),
        }
        self.starts = np.cumsum([0] + [len(i) for i in self.groups.values()], dtype=np.int32)
        self.pairs = np.ascontiguousarray(sum(self.groups.values(), []), dtype=np.int32)
        assert (
            self.pairs.shape == (self.starts[-1], 2)
            and self.pairs.min() >= 0
            and self.pairs.max() < m.ngeom
        )
        self.scratch = mj.MjData(m)
        self.mould = m.geom('mould').id
        self.pads = set(sum(v.grips, []))

    def distances(self, poses, verify=False):
        m = self.m
        d = self.scratch
        if (
            poses.dtype != np.float64
            or poses.shape != (len(poses), m.nq)
            or not poses.flags.c_contiguous
            or not np.isfinite(poses).all()
        ):
            raise ValueError('invalid physical buffer')
        out = np.empty((len(poses), len(self.groups), 3), dtype=np.float64)
        mj.mj_resetData(m, d)
        mj.mj_forward(m, d)
        count = native()(
            m._address,
            d._address,
            len(poses),
            poses.ctypes.data,
            len(self.groups),
            self.starts.ctypes.data,
            self.pairs.ctypes.data,
            out.ctypes.data,
        )
        if count <= 0 or not np.isfinite(out).all() or out[:, :, 1:].min() < 0:
            raise ArithmeticError('geometry query failed')
        result = {}
        for j, key in enumerate(self.groups):
            i = int(np.argmin(out[:, j, 0]))
            distance, a, b = out[i, j]
            result[key] = dict(
                mm=float(distance), index=i, parts=[self.v.names[int(a)], self.v.names[int(b)]]
            )
            if verify:
                d.qpos[:] = poses[i]
                mj.mj_forward(m, d)
                true = min(
                    mj.mj_geomDistance(m, d, int(a), int(b), 2.0, None) * 1.0e3
                    for a, b in self.groups[key]
                )
                if abs(true - distance) > 0.002:
                    raise ArithmeticError('broad phase validation')
                result[key]['full_mm'] = float(true)
        return result

    def check(self, poses, keys, verify=False):
        """At the pickup pose request 10 micrometres of pad overlap per side on a scratch model.
        This tests opposed shapes and linkage travel, never retention or force production.
        """
        m, d = self.m, self.scratch
        record = self.distances(poses, verify=verify)
        pairs = set()
        # Sampled self contacts along the whole corridor and feeder contacts before lift.
        for i, q in enumerate(poses):
            d.qpos[:] = q
            # mj_fwdPosition updates derived geometry before computing contact candidates.
            mj.mj_fwdPosition(m, d)
            for (a, b), depth in zip(d.contact.geom, d.contact.dist):
                if depth >= -1.0e-7:
                    continue
                arm1 = m.geom_contype[a] == ROBOT
                arm2 = m.geom_contype[b] == ROBOT
                if not (arm1 or arm2):
                    continue
                if (arm1 and arm2) or i <= keys[2]:
                    if (a == self.mould and b in self.pads) or (b == self.mould and a in self.pads):
                        continue
                    pairs.add((self.v.names[a], self.v.names[b]))
        d.qpos[:] = poses[keys[2]]
        d.qpos[self.v.n] -= 0.00001
        d.qpos[self.v.n + 1] -= self.v.r.spec.sign * 0.00001
        mj.mj_forward(m, d)
        depths = [
            min(float(mj.mj_geomDistance(m, d, i, self.mould, 1.0, None)) * 1.0e3 for i in g)
            for g in self.v.grips
        ]
        for (a, b), dist in zip(d.contact.geom, d.contact.dist):
            if dist >= -1.0e-7:
                continue
            if m.geom_contype[a] != ROBOT and m.geom_contype[b] != ROBOT:
                continue
            if (a == self.mould and b in self.pads) or (b == self.mould and a in self.pads):
                continue
            pairs.add((self.v.names[a], self.v.names[b]))
        record.update(
            unplanned=sorted(pairs),
            contact_mm=depths,
            opposed=bool(all(-0.02 < z < -0.001 for z in depths)),
        )
        return record
