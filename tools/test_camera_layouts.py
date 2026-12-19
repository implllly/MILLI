"""Regression tests for the camera assemblies in Everyday task layouts."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

import milli_sim
from engine.milli_robots.motion import Arm, standby


class CameraLayouts(unittest.TestCase):
    def test_initial_clearance(self):
        # Inspect the first collision pass, before settling can push a loose
        # cable or leaf out of an incorrectly intersecting layout.
        cases = [
            ("piper", "mac-usb", 0),
            ("piper", "p52", 0),
            ("piper", "x230", 0),
            ("dual_piper", "p52", 7),
            ("dual_piper", "p52", 31),
            ("piper", "p52", 38),
            ("dual_piper", "mac-usb", 116),
            ("piper", "cabinet", 42),
            ("piper", "cabinet-stocked", 42),
            ("dual_piper", "cabinet-stocked", 7),
            ("dual_piper", "cabinet", 42),
            ("dual_piper", "cabinet-stocked", 42),
            ("dual_piper", "yellow-leaf", 42),
        ]
        with milli_sim.session():
            from milli_living import task
            from milli_living.roster import compile_rig

            for robot, name, seed in cases:
                with self.subTest(robot=robot, task=name, seed=seed):
                    scene = task("life/" + name, robot).scene(seed)
                    model, chains, _ = compile_rig(robot, scene)
                    data = mj.MjData(model)
                    arms = [Arm(model, chain) for chain in chains]
                    standby(model, data, robot, arms, balcony=name == "yellow-leaf")
                    collisions = [
                        (model.geom(a).name, model.geom(b).name, contact.dist)
                        for contact in data.contact
                        for a, b in [contact.geom]
                        if contact.dist < 0
                        and any(model.geom(i).name.endswith("_collision") for i in (a, b))
                    ]
                    self.assertEqual(collisions, [])
                    scene.bind(model, data, arms)

    def test_render_geometry(self):
        with milli_sim.session(), TemporaryDirectory() as tmp:
            from milli_living.render import descriptor
            from milli_living.roster import compile_rig

            for robot in ("ac", "piper", "dual_piper", "panda", "l5", "tianji"):
                with self.subTest(robot=robot):
                    model, _, _ = compile_rig(robot)
                    records = descriptor(model, Path(tmp), robot)
                    self.assertEqual(
                        [int(row["code"]) for row in records],
                        np.flatnonzero(model.geom_group == 2).tolist(),
                    )
                    names = [row["name"] for row in records]
                    self.assertEqual(
                        names.count("head_bracket0_visual"), int(robot not in ("ac", "tianji"))
                    )
                    self.assertEqual(
                        sum(n.endswith("riser_visual") for n in names),
                        {"piper": 1, "dual_piper": 2}.get(robot, 0),
                    )
                    if robot == "ac":
                        with np.load(Path(tmp) / "geometry.npz", allow_pickle=False) as geometry:
                            scanned = {
                                row["name"] for row in records if "c" + row["code"] in geometry
                            }
                            self.assertEqual(
                                scanned,
                                {"vis_right_link16", "vis_right_link17", "vis_right_link18"},
                            )


if __name__ == "__main__":
    unittest.main()
