"""A classic, non-learning one-shot visual controller for MILLI task 29.
The policy reads only the first left wrist image, the instruction and two TCP poses.
"""

from pathlib import Path
from commands import plan, TASK, BATCH, ReplayPlan
from reader import image, predict, pitch


class WristTray:
    def __init__(self, interface):
        assert interface.task == TASK and interface.arm == 'ac' and interface.start == 'feed'
        assert interface.profile == 'rgb_proprio' and 'left_wrist' in interface.cameras
        assert interface.action == 'joint' and interface.chunk == BATCH and interface.hz == 1000
        if interface.horizon != 7665:
            raise ValueError('use original 7665-command slide budget')
        self.reference = image(Path(__file__).resolve().parent / 'A00', 'left_wrist')
        self.reset()

    def reset(self):
        self.play = None
        self.decision = None

    def act(self, o):
        if self.play is None:
            assert o['time_s'][0] == 0 and o['exposure_s'][0] == 0
            rgb = o['images']['left_wrist']
            s = predict(self.reference, rgb, o['instruction'], 'left_wrist')['result']['all']
            slot = int(s['choice'])
            spacing = pitch(self.reference, rgb)
            effective = 40.0 if slot == 1 else spacing
            motor = plan(o['tcp'], slot, effective)
            assert motor.shape == (7665, 14)
            self.decision = dict(
                slot=slot,
                order=list(map(int, s['order'])),
                estimate_mm=float(spacing),
                used_mm=float(effective),
            )
            self.play = ReplayPlan(motor)
        return self.play.act(o)


def make(interface):
    return WristTray(interface)
