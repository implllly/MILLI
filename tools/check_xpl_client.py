"""CPU checks for the XPolicyLab launcher and installed upstream deployment loops."""
import asyncio
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from xpl_client import HOME, agent, manifest_for, parse_args, plan, run_client
from client_server.ws.model_server import PolicyServer, PolicyServerConfig
from milli_eval.capture import policy_session
from milli_xpl import make, stream
from milli_xpl_deploy import make as deploy
from check_xpolicylab import port, sample


class ClientTests(unittest.TestCase):
    def args(self, *argv):
        with patch.object(sys, "argv", ["client", "--policy_name", "demo_policy", *argv]):
            return parse_args()

    def test_cli_manifest_and_fresh_layouts(self):
        args = self.args("--additional_info", "action_type=ee,ckpt_name=demo,frames=6,stream=false")
        spec = plan(args, {"task": "lens", "frequency": 10,
                           "held_out": [{"seed": 31}], "episodes": [{"seed": 1}]})
        self.assertEqual(spec["cases"], [{"seed": 31}])
        self.assertNotIn("checkpoint_sha256", spec)
        self.assertEqual(spec["defaults"]["hz"], 10)
        self.assertEqual(spec["defaults"]["action"], "pose_base")
        self.assertEqual(spec["defaults"]["agent"], "milli_xpl:make")
        self.assertEqual(spec["defaults"]["arm"], "ac")
        with self.assertRaises(ValueError):
            plan(args, {"task": "lens", "held_out": [{"seed": 1}], "episodes": [{"seed": 1}]})
        spec = plan(self.args("--task_name", "rj45", "--seed", "17", "--episodes", "2",
                              "--env_cfg_type", "milli_single6", "--hand", "right"))
        self.assertEqual(spec["cases"], [{"seed": 17}, {"seed": 18}])
        self.assertEqual(spec["defaults"]["track"], "random")
        self.assertEqual(spec["defaults"]["number"], 1)
        self.assertEqual(spec["defaults"]["hand"], "right")
        self.assertEqual(spec["defaults"]["agent"], "milli_xpl:stream")
        self.assertEqual(agent(SimpleNamespace(policy_name="Mem_0")), "milli_xpl_deploy:make")

    def test_checkpoint_dataset_resolution(self):
        expected = HOME / "data/MILLI/lens40/milli_dual6/manifest.json"
        full = "MILLI-lens40-milli_dual6-joint-0"
        for name in ("lens40", full):
            args = self.args("--additional_info", f"ckpt_name={name},action_type=joint")
            with patch.object(Path, "is_file", return_value=True):
                self.assertEqual(manifest_for(args), expected)
        for name in ("RoboDojo-lens40-milli_dual6-joint-0", full[:-1]+"1",
                     full.replace("dual6", "single6"), full.replace("joint", "ee")):
            self.assertNotEqual(self.args("--ckpt_name", name).dataset_name, "lens40")
        args = self.args("--ckpt_name", "MILLI-my-run-name-milli_dual6-joint-12", "--seed", "12")
        self.assertEqual(args.dataset_name, "my-run-name")

    def test_checkpoint_paths_never_search(self):
        for path in ("/data/lens40", "../../lens40", "./lens40/", r"X:\models\lens40", "experiment.ckpt",
                     "/models/MILLI-lens40-milli_dual6-joint-0"):
            args = self.args("--additional_info", f"ckpt_name={path},action_type=joint")
            self.assertEqual(args.ckpt_name, path.replace("\\", "/").rstrip("/").split("/")[-1])
            with patch.object(Path, "is_file", side_effect=AssertionError("unexpected manifest probe")):
                self.assertIsNone(manifest_for(args))
        with patch.dict(os.environ, MILLI_XPL_MANIFEST="/data/test/manifest.json"):
            self.assertEqual(manifest_for(self.args("--ckpt_name", "/models/lens40")),
                             Path("/data/test/manifest.json"))

    def test_worker_endpoint_and_contract(self):
        args = self.args("--eval_batch", "true", "--action_type", "ee", "--env_cfg_type", "milli_single6")
        with patch("xpl_client.subprocess.run") as call, patch("xpl_client.publish") as publish:
            call.return_value.returncode = 0
            publish.return_value = dict(scored=1, planned=1, passed=0, verification=dict(complete=True))
            run_client(args, "plan.json", "out", {"MILLI_XPL_URL": "ws://localhost:18888"})
            self.assertEqual(call.call_count, 1)
            worker = call.call_args_list[0].kwargs["env"]
        self.assertEqual(worker["MILLI_XPL_BATCH"], "1")
        self.assertEqual(worker["MILLI_XPL_URL"], "ws://localhost:18888")
        with patch.dict(os.environ, worker):
            with self.assertRaisesRegex(ValueError, "action mode"):
                make(port(hand="left"))
            with self.assertRaisesRegex(ValueError, "arm or gripper count"):
                make(port(action="pose_base"))
            p = make(port(hand="left", action="pose_base"))
            obs = dict(sample(), tcp=np.array([0., .3, .4, 0., 0., 0., 1.]), gripper=[.02])
            self.assertEqual(p.observation(obs)["state"]["ee_pose"].shape, (7,))

    def test_wire_and_upstream_loop(self):
        class Echo:
            def reset(self):
                self.events = []

            def update_obs(self, obs):
                self.observation = obs
                self.events.append(("update", obs["env_idx"]))

            def get_action(self):
                self.events.append("get")
                return [self.observation["state"]] * 2

            def update_obs_batch(self, obs):
                item, = obs
                self.update_obs(item)

            def get_action_batch(self, indices):
                if indices != [0]:
                    raise ValueError("unexpected environment index")
                return [self.get_action()]

            def on_trial_end(self, payload):
                self.events.append("end")

        model = Echo()

        def exercise(url):
            for mode in (stream, deploy):
                for batch in ("0", "1"):
                    with self.subTest(mode=mode.__module__, batch=batch), patch.dict(
                        os.environ, MILLI_XPL_URL=url, MILLI_XPL_BATCH=batch,
                        MILLI_XPL_DEPLOY_POLICY="demo_policy", MILLI_XPL_TIMEOUT="10"
                    ):
                        p = mode(port(task="life/lens", horizon=3))
                        obs = sample()
                        with policy_session(p):
                            p.reset()
                            for _ in range(3):
                                np.testing.assert_array_equal(p.act(obs), np.r_[obs["q"][:6], .021,
                                                                               obs["q"][6:], .043])
                        self.assertEqual(model.events, [("update", 0), "get", ("update", 0),
                                                         ("update", 0), "get", "end"])
                        self.assertNotIn("seed", model.observation)
                        self.assertNotIn("reward", model.observation)
                        self.assertIsNone(p.client)

        async def run():
            server = PolicyServer(model, PolicyServerConfig(host="127.0.0.1", port=0))
            await server.start()
            try:
                await asyncio.to_thread(exercise, server.url)
            finally:
                await server.stop()

        asyncio.run(run())

    @patch.dict(os.environ, MILLI_XPL_DEPLOY_POLICY="demo_policy", MILLI_XPL_BATCH="0")
    @patch("milli_xpl.WsModelClient")
    def test_deploy_cleanup(self, ws):
        client = ws.return_value
        client.call.side_effect = lambda name, **kw: np.zeros((2, 14)) if name == "get_action" else None
        p = deploy(port(task="life/lens", horizon=3))
        with self.assertRaisesRegex(RuntimeError, "physics interrupted"):
            with policy_session(p):
                p.reset()
                p.act(sample())
                worker = p.worker
                raise RuntimeError("physics interrupted")
        self.assertFalse(worker.is_alive())
        self.assertIsNone(p.client)
        client.call.side_effect = ValueError("model unavailable")
        with self.assertRaisesRegex(RuntimeError, "deploy loop failed"):
            with policy_session(p):
                p.reset()
                worker = p.worker
                p.act(sample())
        self.assertFalse(worker.is_alive())
        self.assertEqual(client.close.call_count, 2)

    @patch.dict(os.environ, MILLI_XPL_PROTOCOL="legacy_tcp", MILLI_XPL_URL="ws://127.0.0.1:12000")
    @patch("client_server.tcp.model_client.ModelClient")
    def test_legacy_lifecycle(self, tcp):
        p = make(port())
        with policy_session(p):
            p.reset()
        self.assertEqual(tcp.call_args.kwargs["port"], 12000)
        tcp.return_value.call.assert_called_once_with("reset")
        tcp.return_value.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
