"""Run from the checkout with python -m unittest milli_lerobot.test_bridge."""
import io
from types import SimpleNamespace
import unittest

import numpy as np

from .ac_one import VIEWS, active_targets, encode, resample
from .sim import tick_at
from .wire import receive, send


class BridgeTest(unittest.TestCase):
    def setUp(self):
        self.port = SimpleNamespace(control_hand="left", hz=50,
                                    low=[-2.] * 6 + [0.], high=[2.] * 6 + [.088])
        self.obs = dict(q=np.arange(6.), finger_q=np.array([.01, .016]),
                        images={k: np.full((2, 3, 3), i, np.uint8) for i, k in enumerate(VIEWS)},
                        plug="must not cross the bridge")

    def test_both_hands(self):
        for hand in ("left", "right"):
            self.port.control_hand = hand
            data = encode(self.obs, hand, np.zeros(8))
            self.assertEqual(set(data), {"state", *VIEWS})
            self.assertEqual(data["state"].dtype, np.float32)
            self.assertEqual(data["state"][7 if hand == "left" else 0], 0)
            for i, name in enumerate(VIEWS):
                self.assertEqual(data[name][0, 0, 0], i)
            goal, = active_targets(data["state"][None], self.port)
            np.testing.assert_allclose(goal, [0, 1, 2, 3, 4, 5, .026])

    def test_current_target_and_end_of_chunk(self):
        raw = np.zeros((30, 14))
        raw[:, 0] = np.arange(30) / 30
        raw[:, 1] = 3.
        raw[:, 6] = -3.5
        commands, clips = resample(raw, self.port, 40)
        np.testing.assert_allclose(commands[:, 0], np.arange(1, 41) / 50)
        self.assertEqual(clips, 80)
        self.assertEqual(commands[-1, 6], .088)
        with self.assertRaises(ValueError):
            resample(raw, self.port, 49)

    def test_invalid_actions(self):
        for bad in (np.zeros((2, 7)), np.full((30, 14), np.nan), np.zeros(14)):
            with self.assertRaises(ValueError):
                active_targets(bad, self.port)

    def test_no_clock_drift(self):
        times = np.array([tick_at(i) for i in range(451)])
        self.assertEqual(times[-1], 750)
        self.assertEqual(set(np.diff(times)), {1, 2})
        self.assertLess(np.max(abs(times / 50 - np.arange(451) / 30)), .01)

    def test_wire(self):
        f = io.BytesIO()
        send(f, **encode(self.obs, "left", np.zeros(8)))
        send(f, action=np.arange(14))
        f.seek(0)
        first = receive(f)
        np.testing.assert_array_equal(first["head"], self.obs["images"]["head"])
        np.testing.assert_array_equal(receive(f)["action"], np.arange(14))
        with self.assertRaises(EOFError):
            receive(f)
