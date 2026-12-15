"""Calibrated one-frame slide baseline. Inputs are the initial public TCP array,
a slot decision and a pitch estimate. Nothing from the grading scene is accepted.
The nominal planning model is separate from the simulator that executes the actions.
"""

from dataclasses import replace
import numpy as np
from scipy.spatial.transform import Rotation
from microstage.station import Fixture, route, tape
from microstage.cell import Rig

TASK = 'metrology.slide.guided/v2'
BATCH = 24
BASE_M = np.array([0.0, 0.0, 0.085])  # Fixed base_link in the released AC-One CAD.


def infer(tcp, slot, pitch):
    """The two tool frames at reset register the deck and the middle of the tray."""
    u = np.asarray(tcp, dtype=float).reshape(2, 7)
    if not np.all(np.isfinite(u)) or slot not in range(3) or not 37.0 <= pitch <= 43.0:
        raise ValueError('invalid initial observation or estimate')
    c = Fixture(cradle=True, ratio=12.0, step=50.0)
    frames = [Rotation.from_quat(q[3:]).as_matrix() @ c.orient(i).T @ c.Rm for i, q in enumerate(u)]
    if not np.allclose(frames[0], frames[1], atol=1e-6, rtol=0):
        raise ValueError('tool frames disagree')
    T = frames[1]
    yaw = np.rad2deg(np.arctan2(T[1, 0], T[0, 0]))
    x = (u[:, :3] + BASE_M) * 1000.0
    at = x[1] - T @ (c.home[4:7] + c.arm_shift(1))
    tray = np.array(c.tray) + T.T @ (x[0] - at) - c.home[:3] - c.arm_shift(0)
    return replace(
        c,
        X=float(at[0]),
        Y=float(at[1]),
        Z=float(at[2]),
        yaw=float(yaw),
        tray=tuple(map(float, tray)),
        pitch=float(pitch),
        target_slot=int(slot),
    )


def plan(tcp, slot, pitch):
    c = infer(tcp, slot, pitch)
    rig = Rig(c)
    # Use the archived dual-arm handover height (microstage/repeat.py, series N04-N06).
    motor, _, sections = tape(rig, route(slot=slot, slide_z=-0.012, reload=0.012))
    assert np.array_equal(motor[:, [6, 14]], motor[:, [7, 15]])
    u = np.c_[motor[:, :6], motor[:, 6] + motor[:, 7], motor[:, 8:14], motor[:, 14] + motor[:, 15]]
    assert len(sections) == len(u) and u.shape[1] == 14 and np.all(np.isfinite(u))
    return np.ascontiguousarray(u)


class ReplayPlan:
    """Deliver joint setpoints to the standard evaluation harness in small chunks."""

    def __init__(self, actions):
        self.actions = actions
        self.reset()

    def reset(self):
        self.i = 0

    def act(self, observation):
        i = self.i
        self.i += BATCH
        return self.actions[i : i + BATCH]
