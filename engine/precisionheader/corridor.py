"""Geometric authoring only. No clocks, commands or feedback.
Path samples are in millimetres and degrees. Full q arrays are evaluated on
scratch data exclusively. The scene reset receives only the first open pose.
"""

from dataclasses import dataclass
import math
import numpy as np
from scipy.spatial.transform import Rotation
from throughhole.model import H, R3, vector, LAND
from workpose.kinematics import candidates
from openports.reach import body_seed


@dataclass
class Path:
    xyz: np.ndarray
    heading: np.ndarray
    gap: np.ndarray
    part: np.ndarray
    ids: tuple
    height: float
    face: int
    shift: float

    def rotations(self, s):
        return Rotation.from_euler('z', self.heading, degrees=True).as_matrix() @ s.C

    def drive_space(self, s, q):
        a = s.poses(q, self.gap)
        a[:, s.j :] = self.part
        return a


def release_gap(face, width, height):
    """Bound pad withdrawal by the height and outline of surrounding packages, in the PCB frame.

    The 4.0 mm shank reaches 1.70 mm behind the gripping face. Other material
    further out is more than 10 mm above the board. Leave 45 percent of the
    lateral clearance as reserve until the moving wrist is above all packages.
    """
    from throughhole.model import occupied
    from .design import footprint

    room = math.inf
    for name, xy, yaw, dims in occupied():
        if dims[2] < height - 0.99 + LAND:
            continue
        outline = footprint(xy, yaw, dims[:2] * 0.5) @ R3(face)[:2, :2]
        lo, hi = outline.min(0), outline.max(0)
        if lo[0] >= 2.0 or hi[0] <= -2.0:
            continue
        room = min(room, max(lo[1], -hi[1]) - width * 0.5 - 1.70)
    if room <= 0.05:
        raise ValueError('insufficient clearance to open at the PCB')
    return width + min(4.4, 1.10 * room)


def sweep(s, face, approach, spacing=1.90):
    """Grasp either short or long pair of faces. Rotate in free space, never in the holes."""
    if face not in (0, 180, 90, -90):
        raise ValueError('face')
    c = s.c
    layout = s.layout
    broad = face % 180 == 0
    width, height = (7.62, H / 2) if broad else (5.08, H / 2 + 0.53)
    p = c.world(c.src)
    t = c.at + vector(LAND)
    a = c.magazine + face
    b = a + layout.correction
    away = p - t
    away[2] = 0.0
    away /= np.linalg.norm(away)
    offset = R3(approach) @ away * layout.radius
    u = width + 4.4
    released = release_gap(face, width, height)
    # The two long guards flanking the carrier leave 0.64 mm exposed.
    # The short-face option lifts the pad centre 0.53 mm so its heel clears the guard.
    before = p + vector(height)
    after = t + vector(height)
    plane = max(p[2], t[2]) + height + 28.0
    mid = np.r_[p[:2], plane]
    destination = np.r_[t[:2], plane]
    keys = np.array(
        [
            np.r_[before + offset + vector(39.0), a, u],
            np.r_[before + vector(16.0), a, u],
            np.r_[before, a, u],
            np.r_[before, a, width],
            np.r_[mid, a, width],
            np.r_[destination, b, width],
            np.r_[after + vector(4.5), b, width],
            np.r_[after, b, width],
            np.r_[after, b, released],
            np.r_[after + vector(20.0), b, released],
            np.r_[after - offset * 0.42 + vector(35.0), b, u],
        ]
    )
    out = [keys[0]]
    ids = [0]
    for start, end in zip(keys, keys[1:]):
        mag = end - start
        n = int(
            np.ceil(
                max(np.linalg.norm(mag[:3]) / spacing, 1.6 * abs(mag[3]) / 1.5, abs(mag[4]) / 0.75, 1)
            )
        )
        w = np.linspace(0.0, 1.0, n + 1)[1:]
        step = start + w[:, None] * mag
        if mag[3] != 0:
            step[:, 3] = start[3] + (w * w * (3 - 2 * w)) * mag[3]
        out.extend(step)
        ids.append(len(out) - 1)
    out = np.array(out)
    assert abs(np.diff(out[:, 3])).max() <= 1.5
    part = np.empty((len(out), 7), float)
    part[:, :3] = out[:, :3] - vector(height)
    part[: ids[3], :3] = p
    part[ids[7] :, :3] = t
    part[:, :3] *= 0.001
    part[:, 3:] = np.roll(Rotation.from_euler('z', out[:, 3] - face, degrees=True).as_quat(), 1, axis=1)
    return Path(out[:, :3], out[:, 3], out[:, 4], part, tuple(ids), height, face, approach)


def single(v, path, rotations, anchor=None):
    g = path.ids[3]
    r = v.r
    p = path.xyz * 1e-3
    r.att = rotations[g]
    q = np.empty((len(p), v.n))
    q[g] = body_seed(r, p[g], r.home if anchor is None else anchor)
    for inc, end in [(-1, -1), (1, len(p))]:
        for i in range(g + inc, end, inc):
            r.att = rotations[i]
            q[i] = r.solve(p[i], q[i - inc])
    dq = np.abs(np.diff(q, axis=0))
    if dq.max() > 0.21:
        raise ValueError('branch break')
    margin = np.minimum(q - r.low, r.high - q)
    if margin.min() <= 0.0:
        raise ValueError('limit')
    loc = np.unravel_index(margin.argmin(), margin.shape)
    return q, dict(
        branch='local',
        margin_deg=float(np.degrees(margin.min())),
        limiting_joint=int(loc[1] + 1),
        limiting_sample=int(loc[0]),
        travel_deg=float(np.degrees(dq.sum())),
        max_step_deg=float(np.degrees(dq.max())),
    )


def branches(s, path):
    r = path.rotations(s)
    if s.dbl:
        x = (path.xyz + vector(s.depth)) * 1e-3
        choices, unreachable = candidates(x, r, s.side)
        return choices, dict(
            dead_samples=unreachable, reason='reach' if unreachable else 'joint continuity'
        )
    try:
        return [single(s, path, r)], {}
    except ValueError as exc:
        return [], dict(reason=str(exc)[:120])
