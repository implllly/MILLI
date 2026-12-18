"""CAD clearance probes for setup. Never call env.step or supply a motion to the policy."""

from dataclasses import dataclass

import numpy as np

from engine.milli_robots.models.ac.adapter import PARK
from ethernet.cell import Cell
from ethernet.cord import segments
from usbbay.bimanual import parked
from usbbay.workcell import Live

from .design import Network, ready_shift
from .kinematics import m, mj, project


class StaticUSB(Live):
    """Read the fixture before assigning either arm."""

    def reset(self, *args, **kwargs):
        mj.mj_resetData(self.m, self.d)
        mj.mj_forward(self.m, self.d)


@dataclass(frozen=True)
class Corridor:
    origin: np.ndarray
    frame: np.ndarray
    points: np.ndarray
    gaps: np.ndarray
    keys: tuple
    source: np.ndarray
    edge: np.ndarray

    def full_q(self, c, side, q):
        other = 'R' if side == 'L' else 'L'
        idle = PARK if isinstance(c, Network) else parked(other)
        b = np.tile(idle, (len(q), 1))
        half = self.gaps * 0.0005
        a = np.c_[q, half, half]
        return np.c_[a, b] if side == 'L' else np.c_[b, a]

    def view(self):
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        eye = d.camera('head').xpos * 1000.0
        toward = self.origin - eye
        view_dot = float(toward @ self.frame[:, 0] / np.linalg.norm(toward))
        px = project([self.origin, self.source, self.points[0] * 1000.0])
        pad = np.minimum(px, [639.0, 479.0] - px).min()
        return dict(head_joint_px=px.tolist(), image_margin_px=float(pad), face_cos=view_dot)


def corridor(c, spacing=2.0):
    """An approach, two-sided contact, lift, transport, full depth, open and retreat volume.
    The assembly axis is fixed by the real connector. Rotation of the hand is independent.
    Point spacing is in mm. No time, impedance, actions or object dynamics are defined.
    """
    if isinstance(c, Network):
        o, frame, src = c.target(), c.H, c.start()
        offset = c.offset()
        height, opening, closed = 24.0, 26.0, 10.4
        lift, hover, near, depth = 54.0, [-14.0, 0.0, 7.5], -10.0, 12.82
        withdraw = [[-21.5, 0.0, 25.0, 24.0]]
        # Distinct points across the actual face, not the entire switch.
        edge = (7.95, 6.5)
    else:
        o, frame, src = c.origin, c.R, c.world(c.source())
        offset = np.array([-c.grab, 0.0, c.dz])
        height, opening, closed = 19.0, 27.0, 12.0 if c.item == 'c' else 14.5
        lift, hover, near, depth = 16.0, [-22.0, 0.0, 16.0], -12.0, c.depth
        withdraw = [[depth, 0.0, 22.0, 26.0], [-40.0, 0.0, 33.0, 26.0]]
        edge = (4.4, 1.65) if c.item == 'c' else (6.8, 3.2)
    s = frame.T @ (src - o)
    controls = np.array(
        [
            np.r_[s + [0.0, 0.0, height], opening],
            np.r_[s, opening],
            np.r_[s, closed],
            np.r_[s + [0.0, 0.0, lift], closed],
            [*hover, closed],
            [near, 0.0, 0.0, closed],
            [depth, 0.0, 0.0, closed],
            [depth, 0.0, 0.0, withdraw[0][3]],
            *withdraw,
        ]
    )
    # The free start is behind the connector. The environment never drives it into position.
    if c.backoff > 0.0:
        start = controls[0] + np.r_[ready_shift(c), 0.0]
        n = int(np.ceil(np.linalg.norm(start - controls[0]) / spacing))
        samples = list(np.linspace(start, controls[0], n + 1))
    else:
        samples = [controls[0]]
    keys = [0]
    for a, b in zip(controls, controls[1:]):
        steps = max(1, int(np.ceil(np.linalg.norm(b - a) / spacing)))
        samples.extend(np.linspace(a, b, steps + 1)[1:])
        keys.append(len(samples) - 1)
    samples = np.array(samples)
    p_mm = (samples[:, :3] + offset) @ frame.T + o
    face = (
        np.array(
            [
                [-0.6, y, z]
                for y in np.linspace(-edge[0], edge[0], 5)
                for z in np.linspace(-edge[1], edge[1], 3)
            ]
        )
        @ frame.T
        + o
    )
    return Corridor(o, frame, p_mm * 0.001, samples[:, 3], tuple(keys), src, face)


def fixture_model(c):
    if isinstance(c, Network):
        cell = Cell(c)
        wire = segments(c.z0, c.cord, c.reach) @ c.H.T + c.start()
        low, high, radius = [-94.0, -676.0], [891.0, 710.0], 2.925
    else:
        cell = StaticUSB(c)
        wire = cell.rope @ c.R.T + c.world(c.source())
        low, high, radius = [112.0, -438.5], [696.0, 438.5], 2.05
    projected = wire[:, :2]
    border = np.minimum(projected - low, high - projected).min() - radius
    return cell.m, float(border)
