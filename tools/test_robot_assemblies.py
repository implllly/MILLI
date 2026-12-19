"""Regression tests for mounted HDF5 robots. Run python -m tools.test_robot_assemblies."""

from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import h5py
import mujoco as mj
import numpy as np

import milli_sim
from engine.milli_robots import resolve, rig


class CameraAssemblies(unittest.TestCase):
    def assert_installed(self, model, key):
        robot = resolve(key)
        self.assertEqual(model.ncam, len(robot.cameras))
        with h5py.File(robot.folder / "robot.h5") as h:
            self.assertEqual(h.attrs["robot"], key)
            self.assertEqual(set(h["cameras"]), set(robot.cameras))
            for name in robot.cameras:
                camera = h["cameras"][name]
                i = model.camera(name).id
                body = model.cam_bodyid[i]
                self.assertEqual(model.body(body).name, camera.attrs["parent"])
                np.testing.assert_allclose(
                    model.cam_pos[i], camera["pos"][:], atol=1e-10
                )
                np.testing.assert_allclose(
                    model.cam_quat[i], camera["quat_wxyz"][:], atol=1e-10
                )
                for field, group in (("visual_geoms", 2), ("collision_geoms", 3)):
                    names = camera[field].asstr()[:]
                    self.assertTrue(len(names))
                    for part in names:
                        j = model.geom(part).id
                        self.assertEqual(model.geom_bodyid[j], body, part)
                        self.assertEqual(model.geom_group[j], group, part)
                        if group == 3:
                            self.assertTrue(
                                model.geom_contype[j] or model.geom_conaffinity[j], part
                            )

    def test_everyday(self):
        for key in ("ac", "piper", "dual_piper", "l5", "panda", "tianji"):
            with (
                self.subTest(key=key),
                milli_sim.environment(
                    task_id="lens",
                    robot=key,
                    observation="proprio",
                    command="joint",
                    horizon=1,
                ) as (_, env),
            ):
                env.reset(seed=42)
                self.assert_installed(env.m, key)
                # The base itself can be non-colliding, but its camera must hit parts.
                geom = env.m.geom("head_housing_collision").id
                self.assertEqual(env.m.geom_contype[geom], rig.FIXED)
                self.assertTrue(env.m.geom_conaffinity[geom] & rig.PART)

    def test_industrial(self):
        for task, key in (
            ("rj45", "panda"),
            ("usb-c", "piper"),
            ("icsp", "l5"),
            ("m3-insert", "ac"),
        ):
            with (
                self.subTest(task=task, key=key),
                milli_sim.environment(
                    task_id=task,
                    robot=key,
                    observation="proprio",
                    command="joint",
                    horizon=1,
                ) as (_, env),
            ):
                env.reset(seed=0)
                self.assert_installed(env.native.a.m, key)

    def test_independent_trees_and_current_drives(self):
        first, _, _, _ = rig.base("ac")
        first.find("worldbody").clear()
        model, chains, _ = rig.compile_model("ac")
        self.assertEqual(model.neq, 0)
        self.assertEqual(model.nu, sum(len(c.joints) for c in chains))
        self.assertTrue(np.all(model.actuator_ctrllimited))
        self.assertEqual(model.geom("guard_left_link6").type[0], mj.mjtGeom.mjGEOM_MESH)

    def test_missing_or_invalid_assembly_fails_closed(self):
        with TemporaryDirectory() as tmp:
            robot = replace(resolve("l5"), folder=Path(tmp))
            factory = robot.adapter().build
            with self.assertRaises(FileNotFoundError):
                factory(robot)
            with h5py.File(robot.folder / "robot.h5", "w") as h:
                h.attrs["format"] = "unknown"
            with self.assertRaisesRegex(ValueError, "unsupported robot assembly"):
                factory(robot)


if __name__ == "__main__":
    unittest.main()
