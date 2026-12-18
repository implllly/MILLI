"""Offline regression tests for data isolation and model switches. No weight loading."""
from pathlib import Path
import json
import os
import tempfile
import unittest
from unittest.mock import patch

from xpl import parser
from xpl_catalog import catalog
from xpl_runtime import Runtime, XPL


class SwitchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.registry = catalog(XPL)["policies"]
        cls.cli = parser()

    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.folder = Path(scratch.name)

    def runtime(self, policy, *args):
        return Runtime(self.cli.parse_args(["eval", "--dry-run", "--policy_name", policy,
                                           "--ckpt_name", "testdata", *args]))

    def test_special_converters(self):
        for name in ("A1", "GO1", "TinyVLA", "Pi_0", "Pi_05", "Pi_0_Fast"):
            rt = self.runtime(name)
            rt.raw = self.folder
            (rt.raw / "manifest.json").write_text(json.dumps(dict(episodes=[{}, {}], frequency=10)))
            argv = rt.training_argv("prepare", self.registry[name])
            self.assertEqual(argv[6:8], ["2", "testdata"])
            if name in ("GO1", "A1"):
                self.assertEqual(argv[8], "10")
            rt.args.prepare_arg = ["other_task"]
            with self.assertRaises(ValueError):
                rt.training_argv("prepare", self.registry[name])

    def test_other_benchmark_or_unavailable(self):
        for name in ("EventVLA", "ViGAR", "GPT_6_Astra_Direct_EEF", "demo_policy", "JoyAI_VL"):
            rt = self.runtime(name, "--train-arg=ignore")
            with self.assertRaises(ValueError):
                rt.training_argv("train", self.registry[name])

    def test_robot_specific_converter(self):
        rt = self.runtime("StarVLA")
        with self.assertRaisesRegex(ValueError, "arx_x5"):
            rt.training_argv("prepare", self.registry["StarVLA"])

    def test_reserved_parameters(self):
        rt = self.runtime("ACT", "--train-arg=--seed=444")
        with self.assertRaises(ValueError):
            rt.training_argv("train", self.registry["ACT"])
        for invalid in ("bench_name=Other", "policy_name=ACT", "port=80", "action_type=ee"):
            with self.assertRaises(ValueError):
                self.runtime("DP", "--set", invalid).deployment()

    def test_profile(self):
        profile = self.folder / "recipes.json"
        profile.write_text(json.dumps({"Pi_05": dict(train=["{python}", "train.py", "{bench_name}",
                                                           "{raw}", "{seed}", "{lerobot3}"],
                                                       env={"MY_ROBOT": "{env_cfg_type}"},
                                                       server=["serve.sh", "{port}", "{checkpoint}"])}))
        rt = self.runtime("Pi_05", "--profiles", str(profile), "--seed", "23")
        self.assertEqual(rt.env["MY_ROBOT"], "milli_dual6")
        self.assertEqual(rt.training_argv("train", {})[2:],
                         ["MILLI", str(rt.raw), "23", str(rt.lerobot3)])
        path, deploy, cfg = rt.deployment()
        self.assertEqual(rt.server_argv(1234, path, deploy, cfg), ["serve.sh", "1234", str(path)])
        self.assertFalse(rt.provenance(path, deploy, cfg)["checkpoint_verified"])

    def test_checkpoint_protection(self):
        rt = self.runtime("Pi_0")
        rt.policy = self.folder
        (rt.policy / "checkpoints" / rt.run).mkdir(parents=True)
        with self.assertRaisesRegex(ValueError, "already exists"):
            rt.guard_native("train")

    def test_legacy_default_paths(self):
        for name in ("KinRT", "Hy_Embodied_05_VLA", "InternW0_delta"):
            rt = self.runtime(name)
            folder, _, cfg = rt.deployment()
            self.assertEqual(folder.name, rt.run)
            self.assertTrue(not any(v and "robodojo" in str(v).lower() for v in cfg.values()))

    def test_isolated_env(self):
        with patch.dict(os.environ, {"ACT_PYTHON": "/act/bin/python"}):
            self.assertEqual(str(self.runtime("ACT").python), "/act/bin/python")
            self.assertNotEqual(str(self.runtime("DP").python), "/act/bin/python")

    def test_learned_policy_formats(self):
        for ver, names in (("v2.1", ["RISE", "Being_H05", "AHA_WAM", "Abot_M0", "LingBot_VA",
                                      "LingBot_VLA", "GR00T_N17"]),
                           ("v3.0", ["DreamZero", "SmolVLA", "InternVLA_A1", "GalaxeaVLA"])):
            for name in names:
                rt = Runtime(self.cli.parse_args(["prepare", "--policy_name", name, "--ckpt_name", "train"]))
                self.assertEqual(rt.managed_version(), ver)
                self.assertEqual(rt.lerobot.parent.name, "lerobot-train-v21")
                self.assertEqual(rt.lerobot3.parent.name, "lerobot-train-v30")
                rt.args.action_type = "ee"
                with self.assertRaisesRegex(ValueError, "joint"):
                    rt.bind_dataset()

    def test_lingbot_steps(self):
        folder = self.folder / "run"
        for name in ("global_step_9", "global_step_52", "global_step_current"):
            (folder / "checkpoints" / name / "hf_ckpt").mkdir(parents=True)
        rt = self.runtime("LingBot_VLA", "--checkpoint", str(folder))
        cfg = rt.deployment()[2]
        self.assertEqual(cfg["env_cfg"], "milli_dual6")
        self.assertEqual(Path(cfg["checkpoint_path"]).parent.name, "global_step_52")

    def test_dreamzero_packed_joints(self):
        rt = self.runtime("DreamZero")
        cfg = rt.deployment()[2]
        self.assertTrue(cfg["native_dojo_action"])
        self.assertEqual(cfg["ctrl_freq"], 10)
        rt = self.runtime("DreamZero", "--upstream")
        rt.env.pop("LEROBOT_DATA_PATH", None)
        with self.assertRaisesRegex(ValueError, "explicit dataset"):
            rt.guard_native("train")

    def test_partial_lerobot(self):
        rt = self.runtime("RISE")
        rt.lerobot = self.folder
        with self.assertRaises(ValueError):
            rt.validate_lerobot("v2.1")


if __name__ == "__main__":
    unittest.main()
