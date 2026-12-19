"""Passive MagSafe 3 field for the 14-inch power drawing. All dynamics use SI units.

This is a reversible finite-face approximation, not a latch. See the calibration
notes for the load observations, geometric assumptions and their uncertainty.
"""

from dataclasses import asdict, dataclass
from math import isfinite

import mujoco as mj
import numpy as np


def pin_contact(collider, solid):
    """Resolve the five metal contact pairs on the near-field clock."""
    if solid.label.startswith(("pogo-", "mag-pad-")):
        collider.set("solref", ".000125 1")


@dataclass(frozen=True)
class Field:
    revision: str = "mac-mag/finite-face-2"
    subdivisions: int = 8
    pull_N: float = 18.632635
    plug_x_mm: float = -0.26
    port_x_mm: float = 1.54
    seat_mm: float = 1.226
    half_span_mm: float = 6.10
    half_height_mm: float = 0.82
    scale_mm: float = 1.148
    taper_mm: float = 4.0
    cutoff_mm: float = 6.0


class MagSafe3:
    """Two reversible alignments of four face samples, driven by pose alone."""

    def __init__(self, m, field=Field()):
        if not isinstance(field.subdivisions, int) or field.subdivisions < 1:
            raise ValueError("Invalid integration subdivisions")
        self.profile = asdict(field)
        if not all(isfinite(v) for k, v in self.profile.items() if k != "revision"):
            raise ValueError("Non-finite field parameter")
        self.subdivisions = field.subdivisions
        self.intermediate = None
        self.ids = np.array([m.body("plug").id, m.body("computer").id])
        self.plug = m.joint("free/plug").qposadr[0]
        self.computer = m.joint("free/computer").qposadr[0]
        y, z = field.half_span_mm, field.half_height_mm
        if min(y, z) <= 0:
            raise ValueError("Invalid field dimensions")
        yz = np.array([[y, z], [y, -z], [-y, z], [-y, -z]])
        self.tip = 1e-3 * np.column_stack((np.full(4, field.plug_x_mm), yz))
        self.port = 1e-3 * np.column_stack((np.full(4, field.port_x_mm), yz))
        self.a = field.scale_mm * 1e-3
        self.start = field.taper_mm * 1e-3
        self.stop = field.cutoff_mm * 1e-3
        gap = (field.port_x_mm - field.plug_x_mm - field.seat_mm) * 1e-3
        if not (0 < gap < self.start < self.stop and self.a > 0 and field.pull_N >= 0):
            raise ValueError("Invalid field geometry or force")
        self.k = field.pull_N * (1 + (gap / self.a) ** 2) ** 2.5 / (4 * gap)
        # RMS distance is at least the separation of the two face centroids.
        self.bound2 = (self.stop + abs(self.tip[0, 0]) + abs(self.port[0, 0])) ** 2

    def wrenches(self, m, d):
        """World [force, torque about COM] for plug and laptop after forward kinematics."""
        i, j = self.ids
        delta = d.xpos[j] - d.xpos[i]
        result = np.zeros((2, 6))
        if delta @ delta >= self.bound2:
            return result
        p = self.tip @ d.xmat[i].reshape(3, 3).T + d.xpos[i]
        q = self.port @ d.xmat[j].reshape(3, 3).T + d.xpos[j]
        # Each correspondence derives from a radial potential of the RMS gap.
        # Summing both potentials avoids switching or snapping at a roll boundary.
        for target in (q, q[::-1]):
            v = target - p
            r2 = (v * v).sum() / 4
            if r2 >= self.stop**2:
                continue
            t = max(0.0, (np.sqrt(r2) - self.start) / (self.stop - self.start))
            f = v * (self.k * (1 - t) ** 2 * (1 + 2 * t) / (1 + r2 / self.a**2) ** 2.5)
            result[0, :3] += f.sum(axis=0)
            result[0, 3:] += np.cross(p - d.xipos[i], f).sum(axis=0)
            result[1, 3:] -= np.cross(target - d.xipos[j], f).sum(axis=0)
        result[1, :3] = -result[0, :3]
        return result

    def step(self, m, d, n):
        """Refresh pose each substep, superpose external loads and preserve caller state."""
        dt = m.opt.timestep
        i, j = self.plug, self.computer
        for _ in range(n):
            delta = d.qpos[j : j + 3] - d.qpos[i : i + 3]
            if delta @ delta >= self.bound2:
                mj.mj_step(m, d)
                continue
            # A 0.5 ms step can move the light tip through the contact pads
            # before the next collision query. Refine only in the near field.
            saved = d.xfrc_applied[self.ids]
            try:
                m.opt.timestep = dt / self.subdivisions
                for k in range(self.subdivisions):
                    mj.mj_step1(m, d)
                    d.xfrc_applied[self.ids] = saved + self.wrenches(m, d)
                    mj.mj_step2(m, d)
                    d.xfrc_applied[self.ids] = saved
                    if k + 1 < self.subdivisions and self.intermediate is not None:
                        self.intermediate(m, d)
            finally:
                d.xfrc_applied[self.ids] = saved
                m.opt.timestep = dt
