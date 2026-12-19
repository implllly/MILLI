"""Episode-wide geometry checks, independent of task completion and camera exposure."""

from itertools import product

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull

# A simulator tolerance for compliant contact, not a hardware safety limit.
LIMIT_MM = 1.0
SUPPORTS = frozenset(
    (
        "desk/top",
        "desk",
        "pad",
        "paper pad",
        "worktop",
        "underlay",
        "towel",
        "entry/floor",
        "balcony/floor",
    )
)


def _vertices(m, i):
    if m.geom_type[i] == mj.mjtGeom.mjGEOM_BOX:
        return np.array(list(product((-1, 1), repeat=3))) * m.geom_size[i]
    if m.geom_type[i] != mj.mjtGeom.mjGEOM_MESH:
        raise ValueError("unexpected finger visual type")
    mesh = m.geom_dataid[i]
    start = m.mesh_vertadr[mesh]
    return m.mesh_vert[start : start + m.mesh_vertnum[mesh]].astype(float)


class SupportCheck:
    """Check the rendered finger vertices against finite horizontal work surfaces."""

    def __init__(self, m, d, pads):
        self.planes = []
        for i in np.flatnonzero(m.geom_bodyid == 0):
            if m.geom(i).name.partition("/panel")[0] not in SUPPORTS:
                continue
            R = d.geom_xmat[i].reshape(3, 3)
            if m.geom_type[i] != mj.mjtGeom.mjGEOM_BOX or not np.allclose(
                R[2], [0, 0, 1]
            ):
                raise ValueError("expected horizontal support box")
            center = d.geom_xpos[i].copy()
            self.planes.append(
                (
                    i,
                    center[2] + m.geom_size[i, 2],
                    center[:2],
                    R[:2, :2].copy(),
                    m.geom_size[i, :2],
                )
            )
        self.top = max((p[1] for p in self.planes), default=-np.inf)
        self.fingers = []
        for i in np.flatnonzero((m.geom_group == 2) & np.isin(m.geom_bodyid, pads)):
            v = _vertices(m, i)
            # A linear projection has an extremum on the convex hull. At
            # edges we fall back to all vertices, not the infinite plane.
            hull = v[ConvexHull(v).vertices]
            self.fingers.append((i, v, hull, m.geom_rbound[i]))

    def deepest(self, d, threshold):
        result = None
        for i, vertices, hull, radius in self.fingers:
            p = d.geom_xpos[i]
            if p[2] - radius >= self.top - threshold:
                continue
            rotation = d.geom_xmat[i].reshape(3, 3)
            z = hull @ rotation[2]
            j = z.argmin()
            low = p[2] + z[j]
            for k, top, center, axes, size in self.planes:
                depth = top - low
                if depth <= threshold:
                    continue
                offset = p[:2] - center
                xy = offset + rotation[:2] @ hull[j]
                if not (abs(xy @ axes) <= size).all():
                    if (abs(offset @ axes) > size + radius).any():
                        continue
                    below = vertices[vertices @ rotation[2] < top - threshold - p[2]]
                    inside = (
                        abs((below @ rotation[:2].T + offset) @ axes) <= size
                    ).all(1)
                    if not inside.any():
                        continue
                    depth = top - p[2] - (below[inside] @ rotation[2]).min()
                threshold = depth
                result = (i, k, depth)
        return result


class CollisionMonitor:
    """Latch violations without changing dynamics, contact callbacks or observation format."""

    def __init__(self, m, d, arms, callback):
        self.callback = callback
        self.dt = m.opt.timestep
        # Use topology instead of body index ranges. This includes welded
        # shells and a separate overview-camera tower on a paired robot.
        roots = {int(m.body_rootid[arm.link]) for arm in arms}
        roots.update(int(m.body_rootid[b]) for b in m.cam_bodyid if b)
        self.robot = np.isin(m.body_rootid[m.geom_bodyid], list(roots))
        self.weld = m.body_weldid[m.geom_bodyid]
        self.opposing = {tuple(sorted(arm.pads)) for arm in arms}
        self.names = [
            m.body(b).name + "/" + (m.geom(i).name or f"geom-{i}")
            for i, b in enumerate(m.geom_bodyid)
        ]
        self.support = SupportCheck(m, d, [pad for arm in arms for pad in arm.pads])
        self.force = np.zeros(6)
        self.steps = self.contact_steps = self.self_steps = 0
        self.depth = self.visual = self.load = 0.0
        self.peaks = {}
        self.violation = None

    def _event(self, i, j, step, **measurements):
        return dict(
            pair=[self.names[i], self.names[j]],
            step=step,
            time_s=step * self.dt,
            **measurements,
        )

    def _sample(self, m, d, step, *, integrated):
        sample = self.support.deepest(d, self.visual)
        if sample is not None:
            i, j, self.visual = sample
            event = self._event(i, j, step, depth_mm=self.visual * 1000)
            self.peaks["visual"] = event
            if self.visual * 1000 > LIMIT_MM and self.violation is None:
                self.violation = dict(reason="finger_through_support", **event)
        if not d.ncon:
            return
        pairs = d.contact.geom
        touched = hit = False
        for n in np.flatnonzero(self.robot[pairs].any(axis=1)):
            i, j = pairs[n]
            mm = -float(d.contact.dist[n]) * 1000
            mj.mj_contactForce(m, d, n, self.force)
            force = float(self.force[0])
            if not np.isfinite(force) or not np.isfinite(mm):
                raise FloatingPointError("non-finite robot contact")
            if mm > self.depth:
                self.depth = mm
                self.peaks["contact"] = self._event(i, j, step, depth_mm=mm)
            if force > self.load:
                self.load = force
                self.peaks["load"] = self._event(i, j, step, normal_N=force)
            internal = (
                self.robot[i]
                and self.robot[j]
                and tuple(sorted((self.weld[i], self.weld[j]))) not in self.opposing
            )
            touched = True
            if internal and force > 1.0e-6:
                hit = True
            if self.violation is None and (mm > LIMIT_MM or hit):
                reason = "robot_self_contact" if hit else "robot_penetration"
                self.violation = self._event(
                    i, j, step, reason=reason, depth_mm=mm, normal_N=force
                )
        if integrated:
            self.contact_steps += int(touched)
            self.self_steps += int(hit)

    def substep(self, m, d):
        if self.callback is not None:
            self.callback(m, d)
        # mj_step leaves contacts and world transforms at the start of this interval.
        self._sample(m, d, self.steps, integrated=True)
        self.steps += 1

    def intermediate(self, m, d):
        # Refined intervals still belong to the same 2 kHz reporting tick.
        if self.callback is not None:
            self.callback(m, d)
        self._sample(m, d, self.steps, integrated=False)

    def boundary(self, m, d):
        # mj_forward refreshes the endpoint, including the last pose of a successful action.
        self._sample(m, d, self.steps, integrated=False)

    @property
    def valid(self):
        return self.violation is None

    def report(self):
        return dict(
            valid=self.valid,
            steps=self.steps,
            limit_mm=LIMIT_MM,
            contact_steps=self.contact_steps,
            self_contact_steps=self.self_steps,
            max_depth_mm=self.depth,
            max_visual_mm=self.visual * 1000,
            max_normal_N=self.load,
            peaks=self.peaks,
            first_violation=self.violation,
        )
