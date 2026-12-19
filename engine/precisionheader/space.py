"""Independent mechanical and optical tests of the candidate reset. No simulation commands."""

from itertools import combinations, product
import numpy as np
import mujoco as mj
from throughhole.model import TOOL, HOUSE, BUSH, PADS, TOP, LAND, R3
from openports.audit import Guard
from robot_views import ac_camera_geom
from workpose.kinematics import SIDES, extension
from openports.sensors import built_in as camera, sight


def pairs(one, two):
    return list(product(map(int, one), map(int, two)))


class Space(Guard):
    def __init__(self, s):
        self.m = m = s.m
        self.v = s
        self.scratch = mj.MjData(m)
        # Approach feasibility tests the active wrist. The policy still sees the full rig.
        self.eyes = [camera(s, key) for key in ('head', s.active_wrist)]
        fixed = np.flatnonzero(
            (m.geom_contype != 0) & (m.geom_contype != TOOL) & (m.body_weldid[m.geom_bodyid] == 0)
        )
        carriers = [
            int(i)
            for i in np.flatnonzero((m.geom_contype == TOOL) & (m.body_weldid[m.geom_bodyid] != 0))
            if i not in s.tool_geoms
        ]
        other = []
        if s.dbl:
            prefix = SIDES[s.side] + '_link'
            other = [i for i in carriers if not m.body(m.geom_bodyid[i]).name.startswith(prefix)]
            carriers = [i for i in carriers if i not in other]
            assert len(carriers) == len(other)
            for arm in (carriers, other):
                assert sum(not ac_camera_geom(m.geom(i).name) for i in arm) == 16
        fingers = [i for i in carriers if m.geom_bodyid[i] in s.finger_ids]
        links = [i for i in carriers if i not in fingers]
        assert len(links) >= 4 and len(fingers) >= 2
        blades = list(map(int, s.tool_geoms))
        active = blades + carriers
        groups = {
            'blade': pairs(blades, fixed),
            'finger': pairs(fingers, fixed),
            'arm': pairs(links, fixed),
        }
        if other:
            groups['other'] = pairs(active, other)
            groups['parked'] = pairs(other, fixed)

        def lineage(i):
            body = m.geom_bodyid[i]
            result = []
            while body != 0:
                result.append(body)
                body = m.body_parentid[body]
            return set(result)

        ancestors = {i: lineage(i) for i in active}
        groups['self'] = [
            (a, b)
            for a, b in combinations(active, 2)
            if len(ancestors[a] ^ ancestors[b]) >= 3
            and not (a in fingers + blades and b in fingers + blades)
        ]
        # Pair all six open barrels against both replacement blades *and* factory hands.
        assert sum(m.geom_contype[i] == BUSH for i in fixed) == s.c.sides * 6
        self.groups = groups
        assert all(groups.values())
        self.starts = np.cumsum([0] + [len(g) for g in self.groups.values()], dtype=np.int32)
        self.pairs = np.ascontiguousarray(sum(self.groups.values(), []), dtype=np.int32)
        assert len(self.pairs) == self.starts[-1]
        self.nylon = set(map(int, np.flatnonzero(m.geom_contype == HOUSE)))

    def contacts(self, path, poses):
        """Carry the nominal mathematical workpiece in scratch data solely to find forbidden intersections."""
        d = self.scratch
        s = self.v
        m = self.m
        failed = set()
        left, right = path.ids[3], path.ids[7]

        def examine():
            for g, h in d.contact.geom[d.contact.dist < -1e-7]:
                a, b = int(g), int(h)
                if m.geom_contype[b] == TOOL:
                    a, b = b, a
                if m.geom_contype[a] != TOOL:
                    # For a nominal perfect placement there is no geometric penetration
                    # of a post or any other moving part either.
                    failed.add((s.names[a], s.names[b]))
                    continue
                if a in s.pads and b in self.nylon:
                    continue
                failed.add((s.names[a], s.names[b]))

        error = 0.0
        angular = 0.0
        wrist = m.body(s.wrist).id
        for stage, (q, p, R) in enumerate(zip(poses, path.xyz, path.rotations(s))):
            d.qpos[:] = q
            mj.mj_fwdPosition(m, d)
            examine()
            error = max(error, float(np.linalg.norm(d.site(s.tip).xpos * 1e3 - p)))
            angular = max(angular, float(np.linalg.norm(d.xmat[wrist].reshape(3, 3) - R)))
        if error > 0.0002 or angular > 3e-6:
            raise ArithmeticError(('kinematic registration', error, angular))
        check = []
        for k in (left, right):
            d.qpos[:] = poses[k]
            sign = 1 if s.dbl else s.r.spec.sign
            d.qpos[s.qjaw] -= 1e-5 * np.array([1, sign])
            mj.mj_fwdPosition(m, d)
            examine()
            check.append(
                [
                    float(min(mj.mj_geomDistance(m, d, i, g, 1.0, None) for g in self.nylon) * 1000)
                    for i in s.pads
                ]
            )
        return dict(
            unplanned=sorted(failed),
            overlap_mm=check,
            opposed=all(-0.015 < a < -0.005 for t in check for a in t),
            fk_mm=error,
            fk_rotation=angular,
        )

    def visibility(self, path, poses):
        s = self.v
        c = s.c
        pts = {
            'source': c.world(c.src) + np.c_[PADS, np.full(6, TOP)] @ R3(c.magazine).T,
            'holes': c.at + np.c_[PADS, np.full(6, LAND)] @ c.R.T,
        }
        scene = {}
        for label, k in [('start', 0), ('pick', 3), ('align', 5), ('seat', 7), ('clear', 10)]:
            d = self.scratch
            d.qpos[:] = poses[path.ids[k]]
            mj.mj_fwdPosition(self.m, d)
            scene[label] = {}
            for cam in self.eyes:
                view = {}
                for name in ('source', 'holes') if k == 0 else (('source',) if k == 3 else ('holes',)):
                    obs = sight(s, d, cam, pts[name])
                    px = np.asarray(obs['px'])
                    wide, high = cam.reference
                    eye = d.camera(cam.name).xpos
                    vec = pts[name] * 1e-3 - eye
                    for geom in s.tool_geoms:
                        R = d.geom_xmat[geom].reshape(3, 3)
                        origin = (eye - d.geom_xpos[geom]) @ R
                        direction = vec @ R
                        u = np.where(abs(direction) < 1e-13, 1e-13, direction)
                        h = s.m.geom_size[geom]
                        lo = (-h - origin) / u
                        hi = (h - origin) / u
                        a = np.maximum(np.minimum(lo, hi).max(1), 0.0)
                        b = np.minimum(np.maximum(lo, hi).min(1), 0.999)
                        for j in np.flatnonzero(b >= a):
                            if obs['arm_in_front'][j] is None:
                                obs['arm_in_front'][j] = s.names[geom]
                    obstruction = []
                    hit = np.zeros(1, np.int32)
                    groups = np.array([0, 0, 0, 0, 1, 0], np.uint8)
                    for ray in vec:
                        distance = np.linalg.norm(ray)
                        length = mj.mj_ray(s.m, d, eye, ray / distance, groups, 1, -1, hit)
                        obstruction.append(
                            s.names[hit[0]] if 0.0 <= length < distance - 0.00002 else None
                        )
                    obs['part_in_front'] = obstruction
                    clear = [
                        bool(
                            -0.5 <= x < wide - 0.5
                            and -0.5 <= y < high - 0.5
                            and z is None
                            and cover is None
                            and depth > 6.0
                        )
                        for (x, y), z, depth, cover in zip(
                            px, obs['arm_in_front'], obs['distance_mm'], obstruction
                        )
                    ]
                    obs['unmasked'] = int(sum(clear))
                    view[name] = obs
                scene[label][cam.name] = view
        return scene


def transverse(s, path):
    if not s.dbl:
        return None
    delta = path.xyz[path.ids[5]] - path.xyz[path.ids[4]]
    delta /= np.linalg.norm(delta)
    handle = path.rotations(s) @ extension(s.side)
    z = handle[path.ids[4] : path.ids[5] + 1, :2]
    x = (z @ delta[:2]) / np.linalg.norm(z, axis=1)
    return dict(
        from_pick_cos=float(x[0]),
        to_board_cos=float(x[-1]),
        mean_cos=float(x.mean()),
        projected_mm=float(np.linalg.norm(z, axis=1).max()),
    )
