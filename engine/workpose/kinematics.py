"""Pure geometry for the measured AC-One. No command buffer or archived task poses.
The analytic inverse is the eight-branch solution in suite.arms, checked against live MuJoCo FK.
No speed or tracking claim is made by this kinematic preflight.
"""

from functools import lru_cache

import mujoco as mj
import numpy as np

from usbbay.bimanual import cams
from usbbay.bimanual import dual as m

SIDES = {'L': 'left', 'R': 'right'}
LO, HI = m.jnt_range[:6].T
assert np.array_equal(m.jnt_range[:8], m.jnt_range[8:])
PI = np.pi


def wrap(a, lo, hi):
    return ((a - (lo + hi) * 0.5 + PI) % (2.0 * PI)) - PI + (lo + hi) * 0.5


def frames(u, side):
    d = mj.MjData(m)
    a = 0 if side == 'L' else 8
    b = m.body('left_link6' if side == 'L' else 'right_link16').id
    site = m.site(SIDES[side] + '_tcp')
    local = site.pos.copy()
    assert np.allclose(local, [0.15297, 0.001786, 0.0])
    p = np.empty((len(u), 3))
    r = np.empty((len(u), 3, 3))
    for k, x in enumerate(u):
        d.qpos[a : a + 6] = x[:6]
        mj.mj_kinematics(m, d)
        r[k] = d.xmat[b].reshape(3, 3)
        p[k] = d.xpos[b] + r[k] @ local
    return p, r


def branches(p, R, side):
    # Centre after subtracting the coaxial wrist translations. +84.5 and -84.5 mm cancel across rotation J5.
    center = p - R @ np.array([0.15297 + 0.02895, 0.001786, 0.0])
    x, y, z = (center - [-0.01602, 0.250 if side == 'L' else -0.250, 0.1465]).T
    a = 0.264
    b = np.hypot(0.245, 0.056)
    delta = np.arctan2(0.056, 0.245)
    for direction in (1, -1):
        base = np.arctan2(y, x) + (PI if direction < 0 else 0.0)
        cs, sn = np.cos(base), np.sin(base)
        f = cs[:, None] * R[:, 0, :] + sn[:, None] * R[:, 1, :]
        side_y = -sn * R[:, 0, 0] + cs * R[:, 1, 0]
        for axis in (1, -1):
            tilt = np.arctan2(-axis * R[:, 2, 0], axis * f[:, 0])
            j5 = np.arctan2(-side_y, axis * np.hypot(f[:, 0], R[:, 2, 0]))
            row = np.sin(tilt)[:, None] * f + np.cos(tilt)[:, None] * R[:, 2, :]
            j6 = np.arctan2(row[:, 1], row[:, 2])
            rho = direction * np.hypot(x, y) - 0.02 - 0.06775 * np.cos(tilt)
            h = z + 0.06775 * np.sin(tilt)
            cosine = (rho * rho + h * h - a * a - b * b) / (2 * a * b)
            ok = abs(cosine) <= 1.0 + 1.0e-10
            span = np.hypot(rho, h) - (a + b)
            for posture in (-1, 1):
                angle = posture * np.arccos(np.clip(cosine, -1.0, 1.0))
                j2 = PI - np.arctan2(h, rho) + np.arctan2(b * np.sin(angle), a + b * np.cos(angle))
                j3 = PI - delta + angle
                j4 = j2 - j3 - tilt
                q = wrap(np.c_[base, j2, j3, j4, j5, j6], LO, HI)
                slack = np.minimum(q - LO, HI - q)
                yield dict(
                    branch=(direction, axis, posture),
                    q=q,
                    valid=ok & (slack.min(1) >= -1.0e-8),
                    slack=slack,
                    reachable=ok,
                    extension_mm=span * 1000.0,
                )


@lru_cache(maxsize=2)
def extension(side):
    """Vector to the outer end of the long transverse protrusion in the actual wrist STL, relative to the TCP."""
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    link = 'left_link6' if side == 'L' else 'right_link16'
    body = d.body(link)
    g = m.geom('vis_' + link).id
    k = m.geom_dataid[g]
    a = m.mesh_vertadr[k]
    n = m.mesh_vertnum[k]
    v = m.mesh_vert[a : a + n] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
    y = 1000.0 * (v - d.site(SIDES[side] + '_tcp').xpos) @ body.xmat.reshape(3, 3)
    # Tool x is the finger approach axis. Select the farthest transverse tip, not the lens origin.
    z = np.linalg.norm(y[:, 1:], axis=1)
    tip = y[z >= z.max() - 4.0]
    if not len(tip) or z.max() < 90.0:
        raise ValueError('inspect this wrist model first')
    return tip.mean(0)


def candidates(p, R, side):
    any_point = np.zeros(len(p), bool)
    arms = []
    for b in branches(p, R, side):
        any_point |= b['valid']
        if not b['valid'].all():
            continue
        q = b['q']
        ad = np.abs(np.diff(q, axis=0))
        if ad.max() > 0.20:
            continue
        pp, rr = frames(q, side)
        p_err = float(np.linalg.norm(pp - p, axis=1).max() * 1.0e3)
        r_err = float(np.linalg.norm(rr - R, axis=(1, 2)).max())
        if p_err >= 2.0e-6 or r_err >= 1.0e-7:
            raise ArithmeticError('inconsistent AC-One FK')
        j = np.unravel_index(b['slack'].argmin(), b['slack'].shape)
        arms.append(
            (
                q,
                dict(
                    branch=list(b['branch']),
                    margin_deg=float(np.degrees(b['slack'].min())),
                    limiting_joint=int(j[1] + 1),
                    limiting_sample=int(j[0]),
                    travel_deg=float(np.degrees(ad.sum())),
                    max_step_deg=float(np.degrees(ad.max())),
                    fk_mm=p_err,
                    fk_rotation_norm=r_err,
                ),
            )
        )
    return arms, int((~any_point).sum())


def project(points):
    # Evaluate the fixed head before adding the moving links. This is a frame bound, not visibility.
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    camera = d.camera('head')
    x = (np.asarray(points) * 0.001 - camera.xpos) @ camera.xmat.reshape(3, 3) * [1.0, -1.0, -1.0]
    if (x[:, 2] <= 0.006).any():
        raise ValueError('behind the head')
    f = cams['head']['K']
    return x[:, :2] / x[:, 2:] * f[:2] + f[2:]
