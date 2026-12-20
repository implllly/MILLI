"""Verify each MJCF, both live edit directions, and the portable scene exports."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import mujoco as mj
import numpy as np

from engine.catalog import ROOT
from milli_sim import Scene


class SceneTests(unittest.TestCase):
    def test_library(self):
        scene = Scene()
        for key, asset in scene.assets.items():
            with self.subTest(asset=key):
                original = mj.MjModel.from_xml_path(str(asset.path))
                d = mj.MjData(original)
                mj.mj_step(original, d)
                self.assertFalse(d.warning.number.any())
                scene.add(key, name="one")
                scene.add(key, name="two", position=(2, 0, 0))
                scene.step()
                for attr in ("ngeom", "njnt", "ncam", "nu", "neq", "ntendon"):
                    self.assertEqual(getattr(scene.model, attr), 2 * getattr(original, attr))
                scene.remove("one")
                self.assertEqual(scene.model.ngeom, original.ngeom)
                scene.remove("two")
                self.assertEqual(scene.model.ngeom, 0)

    def check_export(self, scene, folder):
        output = scene.export_mjcf(Path(folder) / "model.xml")
        self.assertNotIn(ROOT.as_posix(), output.read_text(encoding="utf8"))
        loaded = mj.MjModel.from_xml_path(str(output))
        for attr in ("body_mass", "body_inertia", "body_pos", "qpos0", "geom_size",
                     "geom_contype", "geom_conaffinity", "jnt_type", "actuator_trnid"):
            np.testing.assert_allclose(getattr(loaded, attr), getattr(scene.model, attr),
                                       rtol=1e-12, atol=1e-15, err_msg=attr)
        restored = mj.MjData(loaded)
        for key in ("iterations", "timestep", "impratio", "tolerance", "ccd_iterations",
                    "ccd_tolerance", "disableflags", "enableflags", "solver", "integrator"):
            self.assertEqual(getattr(loaded.opt, key), getattr(scene.model.opt, key))
        if any(i.initial or i.controls for i in scene.instances):
            mj.mj_resetDataKeyframe(loaded, restored, loaded.key("initial").id)
            np.testing.assert_allclose(restored.qpos, scene.data.qpos, atol=1.e-14)
            np.testing.assert_allclose(restored.ctrl, scene.data.ctrl, atol=1.e-14)
        mj.mj_step(loaded, restored)

    def test_layouts(self):
        paths = sorted((ROOT.parent / "scenes").glob("*/*.json"))
        self.assertGreaterEqual(len(paths), 45)
        for path in paths:
            with self.subTest(layout=path.name), TemporaryDirectory() as folder:
                scene = Scene.load(path)
                model, data = scene.compile()
                self.assertEqual(model.ncam, 3)
                self.assertGreaterEqual(model.nu, 8)
                self.assertTrue(scene.tasks)
                self.assertTrue(np.any(model.geom_group < 3))
                # Export captures the initial drawing. The seal's radii are
                # recomputed from strain on every simulation step.
                self.check_export(scene, folder)
                scene.step(20)
                self.assertFalse(data.warning.number.any())
                self.assertTrue(np.isfinite(data.qpos).all())
                pos, ctrl, t = data.qpos.copy(), data.ctrl.copy(), data.time
                extra = scene.add("bearing", name="extra", position=(2, 2, 2))
                scene.remove(extra)
                np.testing.assert_array_equal(scene.data.qpos, pos)
                np.testing.assert_array_equal(scene.data.ctrl, ctrl)
                self.assertEqual(scene.data.time, t)
                scene.step()

    def test_state(self):
        s = Scene()
        old = s.add("bearing")
        keep = s.add("bearing", position=(0, 0, .5))
        s.add("panda", position=(1, 0, 0))
        s.compile()
        s.data.ctrl[0] = .01
        s.step(7)
        time = s.data.time
        q = s.data.joint(keep + "/outer_race").qpos.copy()
        v = s.data.joint(keep + "/outer_race").qvel.copy()
        s.remove(old)
        fixed = s.add("bearing", position=(0, .5, 0), fixed=True)
        self.assertEqual(s.data.time, time)
        self.assertEqual(s.data.ctrl[0], .01)
        np.testing.assert_array_equal(q, s.data.joint(keep + "/outer_race").qpos)
        np.testing.assert_array_equal(v, s.data.joint(keep + "/outer_race").qvel)
        with self.assertRaises(KeyError):
            s.model.joint(fixed + "/outer_race")
        with TemporaryDirectory() as folder:
            file = Path(folder) / "layout.json"
            s.save(file)
            self.assertEqual(Scene.load(file).instances, s.instances)
            self.check_export(s, folder)

    def test_failed_edit_is_atomic(self):
        with TemporaryDirectory() as tmp:
            p = Path(tmp) / "fixture" / "test"
            p.mkdir(parents=True)
            (p / "asset.json").write_text('{"category":"fixture","id":"test"}')
            xml = p / "model.xml"
            xml.write_text('<mujoco><worldbody><geom size=".1"/></worldbody></mujoco>')
            s = Scene(directory=tmp)
            s.add("test")
            model, data = s.compile()
            with self.assertRaises(ValueError):
                s.add("test", name="test")
            with self.assertRaises(ValueError):
                s.add("test", position=[0, np.nan, 1])
            with self.assertRaises(KeyError):
                s.remove("missing")
            xml.write_text("<mujoco><invalid/></mujoco>")
            with self.assertRaises(ValueError):
                s.add("test")
            self.assertIs(model, s.model)
            self.assertIs(data, s.data)
            self.assertEqual(len(s.instances), 1)
            s.step()


if __name__ == "__main__":
    unittest.main()
