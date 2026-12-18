"""Run with bash milli python tools/check_xpolicylab.py after installing XPolicyLab."""
import asyncio
import os
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from client_server.ws.model_server import PolicyServer, PolicyServerConfig

from milli_eval.capture import policy_session
from milli_xpl import make, stream


def port(hand="both", action="joint", width=6, **options):
    n = 2 if hand == "both" else 1
    if action == "pose_base":
        width = 7
    fields = dict(control_hand=hand, action=action, profile="rgb_proprio",
                  cameras=("head", "left_wrist", "right_wrist"), hz=20, chunk=2,
                  low=([-2.]*width + [0.])*n, high=([2.]*width + [.088])*n)
    return SimpleNamespace(**{**fields, **options})


def sample():
    rgb = np.arange(60, dtype=np.uint8).reshape(4, 5, 3)
    return dict(q=np.arange(12)*.1, gripper=np.array([.021, .043]), instruction="插入插头",
                images=dict(head=rgb, left_wrist=rgb+1, right_wrist=rgb+2, review=rgb+3),
                target_q=np.zeros(12), seed=42, socket="hidden", reward=1)


class Contract(unittest.TestCase):
    def test_control_hand_is_independent_of_cameras(self):
        obs = sample()
        obs.update(q=np.arange(6)*.1, gripper=np.array([.031]))
        for hand in ("left", "right"):
            p = make(port(hand))
            packet = p.observation(obs)
            self.assertEqual(set(packet), {"vision", "state", "instruction", "additional_info"})
            self.assertEqual(set(packet["state"]), {"arm_joint_state", "ee_joint_state"})
            self.assertEqual(set(packet["vision"]),
                             {"cam_head", "cam_left_wrist", "cam_right_wrist", "cam_wrist"})
            self.assertIs(packet["vision"]["cam_wrist"], packet["vision"]["cam_" + hand + "_wrist"])
            np.testing.assert_array_equal(packet["vision"]["cam_wrist"]["color"],
                                          obs["images"][hand + "_wrist"])
            np.testing.assert_array_equal(p.actions([packet["state"]])[0], np.r_[obs["q"], .031])
        p = make(port("left", cameras=("head", "right_wrist")))
        self.assertEqual(set(p.observation(obs)["vision"]), {"cam_head", "cam_right_wrist"})

    def test_profiles_and_mounts(self):
        with self.assertRaises(ValueError):
            make(port(profile="state"))
        with self.assertRaises(ValueError):
            make(port(action="delta_tool"))
        p = make(port("single", cameras=("wrist",), profile="rgb"))
        packet = p.observation(dict(images={"wrist": sample()["images"]["head"]}, instruction="go"))
        self.assertEqual(set(packet["vision"]), {"cam_wrist"})
        self.assertEqual(packet["state"], {})
        with self.assertRaisesRegex(ValueError, "Unknown MILLI camera"):
            make(port("single", cameras=("extra",), profile="rgb"))
        p = make(port("single", width=7, cameras=(), profile="proprio"))
        packet = p.observation(dict(q=np.ones(7), gripper=[.07], instruction="go"))
        self.assertEqual(packet["vision"], {})
        self.assertEqual(p.actions([packet["state"]]).shape, (1, 8))

    def test_pose_order_for_both_arms(self):
        obs = sample()
        obs["tcp"] = np.array([.1, 0, .2, .6, 0, 0, .8, .4, .3, .1, 0, 0, 1, 0])
        p = make(port(action="pose_base"))
        state = p.observation(obs)["state"]
        np.testing.assert_array_equal(state["left_ee_pose"], [.1, 0, .2, .8, .6, 0, 0])
        np.testing.assert_array_equal(state["right_ee_pose"], [.4, .3, .1, 0, 0, 0, 1])
        expected = np.r_[obs["tcp"][:7], .021, obs["tcp"][7:], .043]
        np.testing.assert_array_equal(p.actions([state])[0], expected)
        with self.assertRaises(ValueError):
            p.actions(np.zeros((1, 16)))

    def test_invalid_actions_including_unused_tail(self):
        p = make(port())
        state = p.observation(sample())["state"]
        for bad in ([], np.zeros((1, 7)), [{}], [dict(state, seed=[1])],
                    [dict(state, left_ee_joint_state=[.04, .05])], [dict(state, right_arm_joint_state=["x"]*6)],
                    [state, state, dict(state, right_ee_joint_state=[np.nan])],
                    [state, state, dict(state, right_ee_joint_state=[1.])]):
            with self.subTest(bad=bad), self.assertRaises((ValueError, TypeError, KeyError)):
                p.actions(bad)
        self.assertEqual(p.actions(np.zeros((5, 14))).shape, (2, 14))

    @patch("milli_xpl.WsModelClient")
    def test_stream_and_rejected_chunk_cleanup(self, client_class):
        p = stream(port())
        obs = sample()
        chunks = np.zeros((3, 14))
        chunks[:, 0] = [.1, .2, .3]
        client = client_class.return_value
        client.call.side_effect = lambda method, **kw: chunks if method == "get_action" else None
        with policy_session(p):
            p.reset()
            self.assertEqual([p.act(obs)[0] for _ in range(3)], [.1, .2, .1])
        self.assertEqual([c.args[0] for c in client.call.call_args_list],
                         ["reset", "update_obs", "get_action", "update_obs",
                          "update_obs", "get_action", "trial_end"])
        chunks[0, 0] = np.nan
        with self.assertRaises(ValueError):
            with policy_session(p):
                p.reset()
                p.act(obs)
        self.assertEqual(client.close.call_count, 2)
        self.assertIsNone(p.client)

    def test_websocket(self):
        class Model:
            events = []

            def reset(self):
                self.events.append("reset")

            def update_obs(self, obs):
                self.events.append("update")
                self.obs = obs

            def get_action(self):
                self.events.append("get")
                return [self.obs["state"]]*3

            def on_trial_end(self, payload):
                self.events.append("end")
                self.trials.append(payload["trial_id"])

        model = Model()
        model.trials = []

        def run():
            policy = make(port())
            obs = sample()
            for _ in range(2):
                with policy_session(policy):
                    policy.reset()
                    actions = policy.act(obs)
                self.assertIsNone(policy.client)
                row = np.r_[obs["q"][:6], .021, obs["q"][6:], .043]
                np.testing.assert_array_equal(actions, np.stack([row, row]))
                self.assertEqual(model.obs["instruction"], obs["instruction"])
                self.assertEqual(model.obs["additional_info"], {"frequency": 20})
                for name in policy.port.cameras:
                    np.testing.assert_array_equal(model.obs["vision"]["cam_"+name]["color"],
                                                  obs["images"][name])
            self.assertEqual(len(set(model.trials)), 2)
            self.assertEqual(model.events, ["reset", "update", "get", "end"]*2)
            with self.assertRaisesRegex(RuntimeError, "interrupted"):
                with policy_session(policy):
                    policy.reset()
                    raise RuntimeError("interrupted")
            self.assertEqual(model.events[-1], "reset")
            self.assertIsNone(policy.client)

        async def check():
            server = PolicyServer(model, PolicyServerConfig(host="127.0.0.1", port=0))
            await server.start()
            try:
                with patch.dict(os.environ, MILLI_XPL_URL=server.url, MILLI_XPL_CONNECT_TIMEOUT="5"):
                    await asyncio.to_thread(run)
            finally:
                await server.stop()

        asyncio.run(check())


if __name__ == "__main__":
    unittest.main()
