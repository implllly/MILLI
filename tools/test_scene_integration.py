"""Fast regressions for the calibrated layouts and the native task boundary."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import mujoco as mj
import numpy as np

from milli_sim import Scene, open_task

ROOT = Path(__file__).resolve().parents[1] / "scenes"


class SceneIntegration(unittest.TestCase):
    def test_mounted_and_unmounted(self):
        path = ROOT / "industrial/bearing.json"
        empty = Scene.load(path, mounted=False)
        self.assertEqual(empty.compile()[0].nu, 0)
        scene = Scene.load(path)
        model, data = scene.compile()
        self.assertEqual(model.ntendon, 2)
        self.assertEqual(model.tendon_stiffness[model.tendon("arm/rackp").id], 1600000.)
        self.assertEqual(model.tendon_stiffness[model.tendon("arm/rackm").id], 1600000.)
        self.assertEqual(model.ncam, 3)
        self.assertTrue(np.any(data.ctrl))
        scene.remove("arm")
        self.assertEqual(scene.instances, empty.instances)
        self.assertEqual(scene.model.ntendon, 0)
        with self.assertRaises(ValueError):
            scene.open_task()

    def test_cable_and_initial_conditions(self):
        scene = Scene.load(ROOT / "industrial/rj45.json")
        model, data = scene.compile()
        for i in range(14):
            model.body(f"rj45_plug/utp{i}")
            self.assertEqual(model.joint(f"rj45_plug/bend{i}").type[0], mj.mjtJoint.mjJNT_BALL)
        scene.remove("rj45_plug")
        with self.assertRaises(KeyError):
            scene.model.body("rj45_plug/utp0")
        zipper = Scene.load(ROOT / "everyday/zipper.json")
        _, d = zipper.compile()
        self.assertAlmostEqual(d.joint("zipper_garment/tape/across").qpos[0], -.020785, places=6)
        self.assertAlmostEqual(d.joint("zipper_garment/tape/along").qpos[0], .022158, places=6)

    def test_interaction_rebind(self):
        for name, part in (("mac_mag", "mac_mag_plug"), ("earbuds", "earbuds_bud_r")):
            scene = Scene.load(ROOT / f"everyday/{name}.json")
            self.assertTrue(scene.has_external_forces)
            item = next(i for i in scene.instances if i.name == part)
            scene.remove(part)
            self.assertFalse(scene.has_external_forces)
            scene.add(item.asset, name=item.name, position=item.position, quat=item.quat)
            self.assertTrue(scene.has_external_forces)
            scene.step(2)
            self.assertFalse(scene.data.warning.number.any())

    def test_seal_external_load(self):
        s = Scene.load(ROOT / "industrial/piston.json")
        m, d = s.compile()
        joint = d.joint("o_ring/rub0")
        joint.qpos[0] += .00005
        d.qfrc_applied[0] = .001
        applied = d.qfrc_applied.copy()
        s.step()
        np.testing.assert_array_equal(d.qfrc_applied, applied)
        self.assertNotEqual(m.geom("o_ring/cord0").size[0], m.geom("o_ring/cord10").size[0])
        s.remove("o_ring")
        self.assertFalse(s.has_external_forces)

    def test_save_and_scoring_boundary(self):
        with TemporaryDirectory() as folder:
            output = Path(folder) / "test.json"
            scene = Scene.load(ROOT / "industrial/bearing.json")
            with self.assertRaises(ValueError):
                scene.open_task("zipper")
            scene.save(output)
            restored = Scene.load(output)
            self.assertEqual(restored.instances, scene.instances)
            restored.open_task("circlip")
            extra = restored.add("bearing")
            with self.assertRaises(ValueError):
                restored.open_task()
            restored.save(output)
            with self.assertRaises(ValueError):
                Scene.load(output).open_task()
            restored.remove(extra)
            restored.open_task("bearing-lock")

    def test_native_reset(self):
        before = Path.cwd()
        with open_task(task_id="zipper", robot="ac", horizon=1) as task:
            from precisionbench.catalog import hold
            obs, _ = task.reset(seed=17)
            q = task.data.qpos.copy()
            task.step(hold(obs))
            self.assertIn("strict", task.report())
            task.reset(seed=17)
            np.testing.assert_array_equal(task.data.qpos, q)
            self.assertIs(task.model, task.data.model)
        self.assertEqual(Path.cwd(), before)


if __name__ == "__main__":
    unittest.main()
