"""Geometry-only witnesses at the feeder and sight lines from the factory head."""

from dataclasses import replace

import numpy as np

from ethernet.cell import Cell

from .design import Network
from .kinematics import SIDES, cams, m, mj


class Pickup:
    """Query the original station (including mould, cable and moving contacts).
    This static snapshot only addresses approach to the feeder before lift.
    No motion of the lead or connector is assumed after grasp.
    """

    def __init__(self, c, reference):
        self.c = c
        self.models = {'R': reference}
        if not isinstance(c, Network):
            self.models['L'] = reference

    def check(self, side, poses, keys):
        if side not in self.models:
            self.models[side] = Cell(replace(self.c, side=side)).m
        v = self.models[side]
        d = mj.MjData(v)
        with_idle = not isinstance(self.c, Network)
        pads = tuple(v.geom(f'{SIDES[side]}_pad{i}').id for i in (1, 2))
        mould = v.geom('mould').id
        names = [v.geom(i).name for i in range(v.ngeom)]
        arm = [v.body(j).name.startswith(('left_link', 'right_link')) for j in v.geom_bodyid]
        bad = set()
        gap = []
        for idx in range(keys[2] + 1):
            q = poses[idx]
            if with_idle:
                d.qpos[:16] = q
            else:
                d.qpos[:8] = q[:8] if side == 'L' else q[8:]
            mj.mj_forward(v, d)
            if idx in (0, keys[1], keys[2]):
                gap.append([1000.0 * mj.mj_geomDistance(v, d, p, mould, 1.0, None) for p in pads])
            for (i, j), distance in zip(d.contact.geom, d.contact.dist):
                if not (arm[i] or arm[j]) or distance > -1.0e-7:
                    continue
                if (i in pads and j == mould) or (j in pads and i == mould):
                    continue
                bad.add(tuple(sorted((names[i], names[j]))))
        return dict(
            pad_to_mould_mm=gap,
            unexpected_contacts=sorted(bad),
            opposed=bool(min(gap[1]) > 0.0 and np.max(np.abs(gap[2])) < 0.02),
        )


def masking(path, q, side):
    """15 head rays through the socket and five to the plug tip vs the actual visual arm meshes.
    This metric isolates manipulator occlusion. It cannot certify image content.
    """
    d = mj.MjData(m)
    groups = np.zeros(6, dtype=np.uint8)
    groups[2] = 1
    hit = np.zeros(1, dtype=np.int32)

    def rays(pts):
        eye = d.camera('head').xpos
        blocked = 0
        for target in pts:
            vec = target * 0.001 - eye
            distance = np.linalg.norm(vec)
            t = mj.mj_ray(m, d, eye, vec / distance, groups, 0, int(m.camera('head').bodyid.item()), hit)
            if 0.0 <= t < distance - 1.0e-4:
                blocked += 1
        return blocked

    wrist = SIDES[side] + '_wrist'
    K = cams[wrist]['K']
    wrist_px = []
    port = []
    tip = []
    edge = path.source + np.linspace(-3.0, 3.0, 5)[:, None] * path.frame[:, 1]
    for i in (0, 2, 3, 4, 5):
        d.qpos[:] = q[path.keys[i]]
        mj.mj_forward(m, d)
        port.append(rays(path.edge))
        if i < 3:
            tip.append(rays(edge))
            cam = d.camera(wrist)
            z = (edge * 0.001 - cam.xpos) @ cam.xmat.reshape(3, 3) * [1.0, -1.0, -1.0]
            if z[:, 2].min() <= 0.006:
                raise ValueError('part behind the wrist')
            wrist_px.append(z[:, :2] / z[:, 2:] * K[:2] + K[2:])
    px = np.array(wrist_px)
    return dict(
        head_port_blocked_of_15=port,
        head_tip_blocked_of_5=tip,
        wrist_pickup_margin_px=float(np.minimum(px, [639.0, 479.0] - px).min()),
        wrist_tip_px=px[:, 2].tolist(),
    )
