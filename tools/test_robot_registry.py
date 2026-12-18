"""Developer regressions. Run with bash milli python tools/test_robot_registry.py."""
from contextlib import contextmanager
from dataclasses import asdict, replace
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import milli_sim
from engine import milli_robots as robots
from milli_eval import dimensions
from scorecard import unified
from scorecard.schedule import DEFAULTS
from tools import xpl_tasks

ROOT = Path(robots.__file__).parent / "models"


@contextmanager
def selected(models):
    def invalidate():
        dimensions.catalog.cache_clear()
        xpl_tasks.registry.cache_clear()
        xpl_tasks.protocol_v2.catalog.cache_clear()
        xpl_tasks.protocol_v2.digest.cache_clear()

    with patch.object(robots, "MODELS", models):
        invalidate()
        try:
            yield
        finally:
            invalidate()


class Registry(unittest.TestCase):
    def test_removal_does_not_promote_another_robot(self):
        baseline = dimensions.catalog()
        with TemporaryDirectory() as tmp:
            dest = Path(tmp) / "models"
            shutil.copytree(ROOT, dest)
            config = dest / "piper/robot.json"
            data = json.loads(config.read_text())
            data["enabled"] = False
            config.write_text(json.dumps(data))
            for deleted in (False, True):
                if deleted:
                    shutil.rmtree(config.parent)
                with selected(robots.discover(dest)), milli_sim.session() as wc:
                    from milli_layouts import task
                    from milli_living import task as life
                    self.assertEqual(len(wc.index()), 948)
                    self.assertEqual(len(wc.schedule()), 934)
                    with self.assertRaises(ValueError):
                        task(1, "piper")
                    with self.assertRaises(ValueError):
                        life("life/lens", "piper")
                    for key, row in xpl_tasks.registry().items():
                        self.assertEqual(row["robots"], [k for k in baseline[key]["robots"] if k != "piper"])
                    self.assertNotIn("dual_piper", robots.available("industrial", 1))

    def test_directory_only_model(self):
        # Serialize a real rig as a stand-alone XML fixture. No Python plugin,
        # schedule entry, global registration or changes to the checkout.
        with TemporaryDirectory() as tmp, milli_sim.session() as wc:
            from xml.etree import ElementTree as ET
            from milli_living import task as life
            from milli_layouts import task
            from precisionbench.catalog import hold

            folder = Path(tmp) / "test_rig"
            folder.mkdir()
            source = robots.resolve("piper")
            root, files, chains, mounts = source.adapter().build(source)
            self.assertFalse(files)
            # Windows generates engine-relative mesh paths for bundled assets.
            # The XML fixture lives outside that tree and must own its files.
            compiler = root.find("compiler")
            shutil.copytree(Path(compiler.get("meshdir")).resolve(), folder/"meshes")
            compiler.set("meshdir", "meshes")
            ET.ElementTree(root).write(folder/"model.xml", encoding="utf-8")
            cfg = dict(standby=source.standby, effort=source.effort, everyday=["life/lens"],
                       options=dict(
                           chains=[asdict(c) for c in chains], mounts={k: v[0] for k, v in mounts.items()}))
            (folder/"robot.json").write_text(json.dumps(cfg))
            additions = robots.discover(Path(tmp))
            with selected({**robots.MODELS, **additions}):
                self.assertEqual(len(wc.schedule()), 934)
                entries = xpl_tasks.registry()
                self.assertEqual({k for k, t in entries.items() if "test_rig" in t["robots"]},
                                 {"lens"})
                self.assertEqual(entries["lens"]["env_cfg_by_robot"]["test_rig"], "milli_single6")
                with self.assertRaises(ValueError):
                    life("life/binder", "test_rig")
                with self.assertRaises(ValueError):
                    task(1, "test_rig")
                env = life("life/lens", "test_rig").open("proprio", "joint", horizon=1)
                try:
                    first, _ = env.reset(seed=42)
                    self.assertEqual(env.interface().arm, "test_rig")
                    last, _, _, cut, _ = env.step(hold(first))
                    self.assertTrue(cut and env.observation_space.contains(last))
                    self.assertTrue(env.report())
                finally:
                    env.close()
                digest = robots.robot_digest("test_rig")
                asset = next((folder/"meshes").rglob("*.obj"))
                with asset.open("ab") as stream:
                    stream.write(b"\n")
                self.assertNotEqual(digest, robots.robot_digest("test_rig"))
            cfg.update(industrial=[1])
            (folder/"robot.json").write_text(json.dumps(cfg))
            with self.assertRaisesRegex(ValueError, "industrial mount"):
                robots.discover(Path(tmp))

    def test_industrial_inventory(self):
        with milli_sim.session():
            from milli_layouts import task
            pairs = [(i, key) for i in range(1, 34) for key in robots.available("industrial", i)]
            self.assertEqual(len(pairs), 45)
            for number, key in pairs:
                with self.subTest(number=number, robot=key):
                    robot = robots.resolve(key)
                    case = task(number, key)
                    protocol = case.protocol(dict(observation="rgb_proprio", horizon=1))
                    self.assertEqual(protocol.cameras, robot.cameras)

    def test_plan_binds_effective_robot(self):
        robot = robots.resolve("ac")
        changed = replace(robot, effort=(robot.effort[0]-1, *robot.effort[1:]))
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"plan"
            args = SimpleNamespace(arm=robot.key, seed=42, task=["1", "lens"], domain=None,
                                   capability=None, episodes=1, profile=None, output=path)
            saved = unified.save_plan(args, DEFAULTS)
            self.assertEqual(saved["robot_sha256"], robots.robot_digest(robot.key))
            with selected({**robots.MODELS, robot.key: changed}):
                self.assertNotEqual(saved["robot_sha256"], robots.robot_digest(robot.key))
                with self.assertRaisesRegex(ValueError, "robot model"):
                    unified.open_plan(path)

    def test_old_task_selector_is_rejected(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"piper"
            path.mkdir()
            data = json.loads((ROOT/"piper"/"robot.json").read_bytes())
            data["backend"] = "rj45"
            (path/"robot.json").write_text(json.dumps(data))
            with self.assertRaisesRegex(ValueError, "unknown fields"):
                robots.discover(Path(tmp))

    def test_invalid_config(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"invalid"
            path.mkdir()
            (path/"robot.json").write_text('{"effort":[1,2]}')
            with self.assertRaisesRegex(ValueError, "effort limits"):
                robots.discover(Path(tmp))


if __name__ == "__main__":
    unittest.main()
