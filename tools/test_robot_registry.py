"""Developer regressions. Run with bash milli python tools/test_robot_registry.py."""
from contextlib import contextmanager
from dataclasses import asdict, replace
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import milli_sim
from engine import milli_robots as robots
from milli_eval import dimensions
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
            ET.ElementTree(root).write(folder/"model.xml", encoding="utf-8")
            cfg = dict(standby=source.standby, effort=source.effort, everyday=["life/lens"],
                       industrial=[1], backend="rj45", options=dict(
                           chains=[asdict(c) for c in chains], mounts={k: v[0] for k, v in mounts.items()}))
            (folder/"robot.json").write_text(json.dumps(cfg))
            additions = robots.discover(Path(tmp))
            with selected({**robots.MODELS, **additions}):
                self.assertEqual(len(wc.schedule()), 934)
                entries = xpl_tasks.registry()
                self.assertEqual({k for k, t in entries.items() if "test_rig" in t["robots"]},
                                 {"rj45", "lens"})
                self.assertEqual(entries["rj45"]["env_cfg_by_robot"]["test_rig"], "milli_single6")
                with self.assertRaises(ValueError):
                    life("life/binder", "test_rig")
                with self.assertRaises(ValueError):
                    task(2, "test_rig")
                for case in (life("life/lens", "test_rig"), task(1, "test_rig")):
                    env = case.open("proprio", "joint", horizon=1)
                    try:
                        first, _ = env.reset(seed=42)
                        self.assertEqual(env.interface().arm, "test_rig")
                        last, _, _, cut, _ = env.step(hold(first))
                        self.assertTrue(cut and env.observation_space.contains(last))
                        self.assertTrue(env.report())
                    finally:
                        env.close()

    def test_same_rigs_in_registered_industrial_scene(self):
        with milli_sim.session():
            from milli_layouts import task
            from precisionbench.catalog import hold
            for robot in robots.MODELS.values():
                if not robot.enabled or robot.options.get("optional"):
                    continue
                probe = replace(robot, industrial=(1,), backend="rj45")
                with self.subTest(robot=robot.key), selected({**robots.MODELS, robot.key: probe}):
                    env = task(1, robot.key).open("proprio", horizon=1)
                    try:
                        obs, _ = env.reset(seed=42)
                        self.assertEqual(env.native.rig.keys, robot.cameras)
                        self.assertEqual(len(env.interface().low), robot.dof + 1)
                        state, _, _, cut, _ = env.step(hold(obs))
                        self.assertTrue(cut and env.observation_space.contains(state))
                        self.assertIs(env.report()["strict"], False)
                    finally:
                        env.close()

    def test_legacy_rules_are_version_bound(self):
        from milli_eval.registry_compat import PRE_REGISTRY, accepts_rules
        self.assertTrue(accepts_rules(PRE_REGISTRY))
        self.assertFalse(accepts_rules("0"*64))
        with selected({k: s for k, s in robots.MODELS.items() if k != "piper"}):
            self.assertFalse(accepts_rules(PRE_REGISTRY))

    def test_invalid_config(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"invalid"
            path.mkdir()
            (path/"robot.json").write_text('{"effort":[1,2]}')
            with self.assertRaisesRegex(ValueError, "effort limits"):
                robots.discover(Path(tmp))


if __name__ == "__main__":
    unittest.main()
