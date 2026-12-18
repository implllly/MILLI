"""Unit tests for a clean install and shared benchmark workspaces."""
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from xpl_setup import ROOT, Change, apply, changes


class Registration(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="milli suite ")
        self.addCleanup(temp.cleanup)
        self.work = Path(temp.name).resolve()
        self.root = self.work / "MILLI"
        self.utils = self.work / "XPolicyLab/utils"
        self.utils.mkdir(parents=True)
        (self.utils / "setup_env_client.sh").touch()
        self.source = self.root / "examples/xpolicylab"
        shutil.copytree(ROOT / "examples/xpolicylab/env_cfg", self.source / "env_cfg")
        (self.source / "eval_policy.sh").write_text('echo "MILLI received $*"\n')
        self.old = {"other": dict(arm_dim=[7], ee_dim=[1])}
        self.robots = self.utils / "robot/_robot_info.json"
        self.robots.parent.mkdir()
        self.robots.write_text(json.dumps(self.old))
        self.loader = self.utils / "data_loader.py"
        self.loader.write_text('if data_type in {"xspark", "RoboDojo"}:\n    pass\n')
        self.entry = self.work / "scripts/eval_policy.sh"

    def test_fresh_install(self):
        apply(changes(self.root))
        self.assertEqual(changes(self.root), [])
        self.assertEqual(json.loads(self.robots.read_bytes())["other"], self.old["other"])
        self.assertEqual(len(json.loads(self.robots.read_bytes())), 5)
        self.assertEqual(len(list((self.work / "env_cfg").glob("milli_*.yml"))), 4)
        self.assertIn('"MILLI"', self.loader.read_text())
        subprocess.run(["bash", "-n", self.entry], check=True)
        for args in (["--bench_name", "MILLI"], ["--bench_name=MILLI"]):
            out = subprocess.check_output(["bash", self.entry, *args, "--task_name", "lens"], text=True)
            self.assertIn("MILLI received", out)
            self.assertIn("--task_name lens", out)

    def test_chain_is_explicit(self):
        self.entry.parent.mkdir()
        self.entry.write_text('#!/bin/bash\necho "existing $*"\n')
        with self.assertRaisesRegex(ValueError, "--chain"):
            changes(self.root)
        apply(changes(self.root, chain=True))
        out = subprocess.check_output(["bash", self.entry, "--bench_name", "RoboTwin"], text=True)
        self.assertEqual(out.strip(), "existing --bench_name RoboTwin")
        self.assertFalse(changes(self.root))

    def test_conflict_does_not_overwrite(self):
        self.robots.write_text('{"milli_single6": {"arm_dim": [1]}}')
        with self.assertRaisesRegex(ValueError, "conflicting robot"):
            changes(self.root)
        self.assertFalse((self.work / "env_cfg").exists())

    def test_reject_loader_revision(self):
        self.loader.write_text("unknown upstream")
        with self.assertRaisesRegex(ValueError, "unrecognized"):
            changes(self.root)
        self.assertFalse(self.entry.exists())

    def test_rollback_on_error(self):
        original = Change.write
        def interrupted(change, data):
            if change.path == self.loader:
                raise OSError("not writable")
            original(change, data)
        with patch.object(Change, "write", interrupted):
            with self.assertRaises(OSError):
                apply(changes(self.root))
        self.assertEqual(self.robots.read_text(), json.dumps(self.old))
        self.assertFalse(self.entry.exists())
        self.assertEqual(list((self.work / "env_cfg").rglob("*.yml")), [])


if __name__ == "__main__":
    unittest.main()
