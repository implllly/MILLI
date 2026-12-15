"""Task authoring: constrain contact, solve through the corridor, then select a start.
No policy or pre-recorded command sequence enters these geometric decisions.
"""

from dataclasses import replace
import math
import numpy as np
import mujoco as mj
from scipy.optimize import least_squares

from ethernet.arms import rot
from workpose.corridor import corridor
from .audit import Guard, drive_space
from .sensors import built_in, sight


def body_seed(r, position, preferred):
    """Damped six-dimensional IK at one point. Uses the real wrist Jacobian."""
    n = r.n

    def fun(q):
        return np.r_[r.error(q, position), 1.0e-5 * (q - preferred)]

    def jac(q):
        omega = r.error(q, position)[3:] / 0.13
        mj.mj_comPos(r.m, r.d)
        mj.mj_jac(r.m, r.d, r.jp, r.jr, r.p, r.mount)
        x, y, z = omega
        w = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
        angle = np.linalg.norm(omega)
        ratio = 1 / 12 if angle < 1.0e-4 else (1.0 - 0.5 * angle / np.tan(0.5 * angle)) / angle**2
        correction = np.eye(3) - 0.5 * w + ratio * (w @ w)
        return np.vstack([r.jp[:, :n], 0.13 * correction @ r.jr[:, :n], np.eye(n) * 1.0e-5])

    result = least_squares(
        fun,
        np.clip(preferred, r.low, r.high),
        jac=jac,
        bounds=(r.low, r.high),
        xtol=1.0e-10,
        ftol=1.0e-10,
        gtol=1.0e-10,
        max_nfev=85,
    )
    q = result.x
    if np.linalg.norm(r.error(q, position)) > 1.0e-6:
        raise ValueError('seed')
    return r.solve(position, q)


def trace(r, path, q0):
    """Start at the feeder. Verify a continuous branch in *both* directions."""
    p = path.points
    a = path.keys[2]
    q = np.empty((len(p), r.n))
    q[a] = q0
    for direction, last in [(-1, -1), (1, len(p))]:
        for i in range(a + direction, last, direction):
            q[i] = r.solve(p[i], q[i - direction])
    step = np.abs(np.diff(q, axis=0))
    if step.max() > 0.22:
        raise ValueError('discontinuous')
    margin = np.minimum(q - r.low, r.high - q)
    if margin.min() <= 0.0:
        raise ValueError('limit')
    stats = dict(
        min_deg=float(np.degrees(margin.min())),
        travel_deg=float(np.degrees(step.sum())),
        peak_step_deg=float(np.degrees(step.max())),
        limiting_joint=int(margin.min(0).argmin() + 1),
    )
    return q, stats


def look(v, path, poses, which=(0, 2, 4, 6)):
    d = mj.MjData(v.m)
    views = [built_in(v, k) for k in v.cameras]
    sightlines = {}
    front = path.frame[:, 1]
    width = 5.75 if v.c.item == 'a' else 3.95
    x_tip = path.source + np.linspace(-width, width, 5)[:, None] * front
    for i in which:
        d.qpos[:] = poses[path.keys[i]]
        mj.mj_forward(v.m, d)
        record = {}
        for camera in views:
            info = dict(port=sight(v, d, camera, path.edge))
            if i <= 2:
                info['plug'] = sight(v, d, camera, x_tip)
            record[camera.name] = info
        sightlines[str(i)] = record
    return sightlines


def score(row, wrist):
    guard, logs = row['guard'], row['sight']

    def missed(i, k, obj):
        ray = logs[str(i)][k][obj]
        return 1.0 - ray['fraction'] + sum(a is not None for a in ray['arm_in_front']) / len(ray['px'])

    def edge(i, k, obj):
        return max(0.0, 0.10 - logs[str(i)][k][obj]['margin']) ** 2

    terms = {
        'head_plug': 1.4 * missed(0, 'head', 'plug'),
        'head_port': 1.7 * missed(0, 'head', 'port') + 0.4 * missed(2, 'head', 'port'),
        'wrist_plug': 1.1 * missed(0, wrist, 'plug') + 0.6 * missed(2, wrist, 'plug'),
        'wrist_port': 0.4 * missed(4, wrist, 'port') + 0.2 * missed(6, wrist, 'port'),
        'framing': 7.0 * (edge(0, wrist, 'plug') + edge(0, 'head', 'port') + edge(0, 'head', 'plug')),
        'reach': 0.6 * max(0.0, 1.0 - row['min_deg'] / 15.0) ** 2,
        'finger': 0.45 * max(0.0, 1.0 - guard['finger']['mm'] / 2.0) ** 2,
        'body': 0.45 * max(0.0, 1.0 - guard['arm']['mm'] / 30.0) ** 2,
        'bend': 0.4 * row['travel_deg'] / 180.0,
        'tilt': 0.16 * abs(row['pitch']) / 16.0,
        'grip': 0.1 * abs(row['slide']) / 5.0,
    }
    return terms


def staging(c, entry):
    """Entry in degrees. Every embodiment starts at the same free distance from its grasp.
    Rotate only the open hand's approach around the part, at the same height and radius.
    """
    path = corridor(replace(c, backoff=0.0, entry=0.0))
    if c.backoff == 0.0:
        return path
    a = np.deg2rad(entry)
    offset = c.R @ np.array([-np.cos(a), np.sin(a), 0.72]) * c.backoff
    n = int(np.ceil(np.linalg.norm(offset) / 2.0))
    lead = path.points[0] + np.linspace(1.0, 0.0, n, endpoint=False)[:, None] * offset * 0.001
    return replace(
        path,
        points=np.r_[lead, path.points],
        gaps=np.r_[np.full(n, path.gaps[0]), path.gaps],
        keys=(0,) + tuple(n + i for i in path.keys[1:]),
    )


def candidate(v, guard, pitch, flip, slide, entry, anchor=None, gap_tol=0.0, verify=False):
    c = replace(v.c, grab=v.c.grab + slide)
    path = staging(c, entry)
    r = v.r
    r.att = c.R @ rot(-pitch) @ rot(yaw=180 * int(flip)) @ r.fixed
    row = dict(pitch=pitch, flip=flip, slide=slide, entry=entry, grab=c.grab, rejected=[])
    try:
        q0 = body_seed(r, path.points[path.keys[2]], r.home if anchor is None else anchor)
        q, stats = trace(r, path, q0)
    except ValueError as exc:
        row['rejected'].append(exc.args[0][0] if type(exc.args[0]) is tuple else exc.args[0])
        return row, None, None
    row.update(stats, samples=len(q), q_pick=q0.tolist(), q_open=q[0].tolist())
    full = drive_space(v, q, path.gaps)
    record = guard.check(full, path.keys, verify=verify)
    row['guard'] = record
    if not record['opposed'] or record['unplanned']:
        row['rejected'].append('contacts')
    for name in ('finger', 'arm'):
        if record[name]['mm'] <= gap_tol:
            row['rejected'].append(name)
    if not row['rejected']:
        sightlines = look(v, path, full)
        row['sight'] = sightlines
        for k in v.cameras:
            if sightlines['0'][k]['plug']['fraction'] < 1.0:
                row['rejected'].append('outside_' + k)
        if sightlines['0']['head']['port']['fraction'] < 1.0:
            row['rejected'].append('outside_head_port')
        if not row['rejected']:
            row['costs'] = score(row, v.cameras[-1])
            row['cost'] = math.fsum(row['costs'].values())
    return row, q, path


def forward_edge(v):
    """Real finger contact span in the unpitched channel, derived from the mounted pad boxes."""
    d = v.d
    centre = v.r.xyz(d)
    local = d.xmat[v.r.wrist].reshape(3, 3) @ v.r.fixed.T
    edges = []
    for i in sum(v.grips, []):
        if v.m.geom_type[i] != mj.mjtGeom.mjGEOM_BOX:
            raise ValueError('pad shape changed')
        ext = np.sum(abs(local[:, 0] @ d.geom_xmat[i].reshape(3, 3)) * v.m.geom_size[i]) * 1000.0
        coord = (d.geom_xpos[i] * 1000.0 - centre) @ local[:, 0]
        edges.extend([coord - ext, coord + ext])
    return max(edges), min(edges)


def available(row):
    if row['rejected']:
        return False
    eyes = row['sight']['0']
    return not any(
        any(item['arm_in_front'])
        for cam, groups in eyes.items()
        for part, item in groups.items()
        if cam == 'head' or part == 'plug'
    )


class Unsupported(ValueError):
    def __init__(self, record):
        self.record = record
        super().__init__('no mechanically clear and observable starting pose')


def choose(v):
    """Consider opposing wrist rolls, pitches and real grip placement. Keep the socket and lead fixed."""
    g = Guard(v)
    hi, lo = forward_edge(v)
    # Preserve a small radial working allowance without grabbing the strain relief.
    shift = round(float(np.clip(hi + v.c.depth + 2.2 - v.c.grab, 0.0, 4.0)), 3)
    alts = []
    good = []

    def examine(pitch, flip, slide, entry):
        row, q, path = candidate(v, g, pitch, flip, slide, entry)
        if not row['rejected'] and not available(row):
            row['rejected'].append('masked_initial_contact')
        alts.append(row)
        if not row['rejected']:
            good.append((row, q, path))
        return row

    for flip in (False, True):
        for pitch in (0.0, 8.0, 15.0):
            for slide in sorted({0.0, shift}):
                row = examine(pitch, flip, slide, 0.0)
                if 'sight' in row and row['rejected']:
                    # The wrist can see the tip from the flank even if the axial approach is occluded.
                    for angle in (-90.0, 90.0):
                        examine(pitch, flip, slide, angle)
    evidence = dict(
        arm=v.arm,
        station='usb_' + v.c.item,
        tip_span_mm=[float(lo), float(hi)],
        approaches=alts,
        feasible=len(good),
    )
    if not good:
        raise Unsupported(evidence)
    win, q, path = min(
        good, key=lambda item: (round(item[0]['cost'], 8), abs(item[0]['entry']), abs(item[0]['slide']))
    )
    selected, checked, volume = candidate(
        v, g, win['pitch'], win['flip'], win['slide'], win['entry'], verify=True
    )
    assert available(selected) and np.array_equal(q, checked)
    v.c = replace(v.c, grab=selected['grab'])
    v.ready = (checked[0].copy(), float(volume.gaps[0]))
    v.reset()
    if v.d.ncon != 0 or not np.allclose(v.r.xyz(v.d), volume.points[0] * 1.0e3, atol=0.0001, rtol=0.0):
        raise ArithmeticError('live reset differs from preflight')
    selected['reach_from_mould_mm'] = float(
        np.linalg.norm(volume.points[0] - volume.points[volume.keys[2]]) * 1.0e3
    )
    evidence['selected'] = selected
    return evidence
