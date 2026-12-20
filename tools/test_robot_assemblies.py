"""Regression tests for MJCF robots and HDF5 snapshots. Run python -m tools.test_robot_assemblies."""

from dataclasses import replace
from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import h5py
import mujoco as mj
import numpy as np

import milli_sim
from engine.catalog import catalog
from engine.milli_robots import assembly, available, resolve, rig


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
                self.assertAlmostEqual(model.cam_fovy[i], camera["fovy_deg"][()])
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

    def test_standalone_mjcf_matches_snapshot(self):
        assets = catalog()
        for key in available():
            with self.subTest(key=key):
                robot = resolve(key)
                self.assertEqual(assets[key].category, "robots")
                model = mj.MjModel.from_xml_path(str(assets[key].path))
                self.assertEqual(model.nu, (robot.dof + 2) * len(robot.standby))
                self.assert_installed(model, key)

    def test_editable_mjcf_is_the_runtime_source(self):
        asset = catalog()["ur5e"]
        with TemporaryDirectory() as tmp, patch.object(assembly, "ROOT", Path(tmp)):
            folder = Path(tmp) / "robots" / asset.id
            folder.mkdir(parents=True)
            copyfile(asset.path.with_name("asset.json"), folder / "asset.json")
            # A valid snapshot must not silently replace a missing MJCF.
            with self.assertRaisesRegex(FileNotFoundError, "model.xml"):
                rig.base(asset.id)

            # tree() resolves mesh paths so the edit can reuse the original meshes.
            root = asset.tree()
            root.find(".//camera[@name='head']").set("fovy", "47")
            ET.ElementTree(root).write(folder / "model.xml", encoding="utf-8")
            model, _, _ = rig.compile_model(asset.id)
            self.assertEqual(model.cam_fovy[model.cam("head").id], 47)

    def test_everyday(self):
        for key in available("everyday", "life/lens"):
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

    def test_new_wrist_cameras_are_rigid_and_independent(self):
        for key in (
            "ur5e",
            "widowx",
            "kinova_gen3",
            "aloha2",
            "dual_ur5e",
            "yumi",
            "dual_panda",
        ):
            with self.subTest(key=key):
                robot = resolve(key, "everyday", "life/lens")
                model, chains, onboard = rig.compile_model(key)
                self.assertEqual(model.nu, (robot.dof + 2) * len(chains))
                self.assertEqual(onboard.keys, robot.cameras)
                self.assertEqual(model.body_weldid[model.cam("head").bodyid[0]], 0)
                for chain in chains:
                    name = chain.side + "_wrist" if robot.dual else "wrist"
                    body = model.cam(name).bodyid[0]
                    wrist = model.body(chain.wrist).id
                    last_joint = model.joint(chain.joints[-3]).id
                    # A camera on a fixed child of the wrist is valid. A camera
                    # on a moving finger or on the other arm is not.
                    weld = model.body_weldid
                    self.assertEqual(weld[body], weld[wrist])
                    self.assertEqual(weld[body], model.jnt_bodyid[last_joint])
                    bit = rig.LEFT if chain.side == "left" else rig.RIGHT
                    with h5py.File(robot.folder / "robot.h5") as h:
                        proxies = h["cameras"][name]["collision_geoms"].asstr()[:]
                    self.assertTrue(any("housing" in g for g in proxies))
                    for geom in proxies:
                        self.assertEqual(model.geom(geom).contype[0], bit)
                        self.assertTrue(model.geom(geom).conaffinity[0] & rig.PART)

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
