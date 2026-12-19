"""Regression tests for command-boundary triangle checks. No rendering required."""

from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

from engine.milli_living.mesh_audit import audit_meshes
from engine.milli_living.modelkit import slab
from engine.milli_living.roster import compile_rig
from engine.milli_robots import motion


def example(*, mount=False, table=False):
    joint = "" if mount else '<joint name="slide" type="slide" axis="1 0 0"/>'
    scene = (
        '<geom name="desk/panel3" type="box" size=".02 .02 .005"/>'
        if table
        else '<body name="lead"><freejoint/><geom type="box" size=".01 .01 .01"/></body>'
    )
    xml = f"""
    <mujoco><worldbody>
      <body name="robot">{joint}
        <geom name="palm" type="box" size=".002 .003 .004" group="2"
              contype="0" conaffinity="0"/>
      </body>
      {scene}
    </worldbody></mujoco>"""
    m = mj.MjModel.from_xml_string(xml)
    arms = (SimpleNamespace(link=m.body("robot").id, pads=()),)
    return m, arms


def cad(vertices, faces):
    surface = SimpleNamespace(body="lead", label="jacket", vertices=vertices, faces=faces)
    return SimpleNamespace(kit=SimpleNamespace(surfaces=[surface]))


class MeshAudit(unittest.TestCase):
    def test_stationary_mount_and_finite_support(self):
        m, arms = example(mount=True, table=True)
        out = audit_meshes(m, None, arms, [m.qpos0], 50)
        self.assertFalse(out["valid"])
        event = out["violation"]
        self.assertEqual(event["pair"][-1], "world/desk/panel3")
        self.assertEqual(event["fixed"], [True, True])
        self.assertEqual(event["frame"], 0)
        self.assertAlmostEqual(event["depth_mm"], 5, delta=0.01)

        m, arms = example(table=True)
        # Limit applies to the finite block, not to an infinite plane.
        clear = audit_meshes(m, None, arms, [[0.04], [0.0215]], 50)
        self.assertTrue(clear["valid"])
        out = audit_meshes(m, None, arms, [[0.04], [0.0215], [0.020]], 50)
        self.assertEqual(out["violation"]["first_frame"], 2)
        self.assertAlmostEqual(out["max_depth_mm"], 2, delta=0.01)

    def test_cad_overrides_contact_hull_and_respects_void(self):
        m, arms = example(mount=True)
        outer, faces = slab([20, 20, 20])
        inner = outer * 0.65
        shell = cad(np.vstack((outer, inner)), np.vstack((faces, faces[:, ::-1] + len(inner))))
        self.assertTrue(audit_meshes(m, shell, arms, [m.qpos0], 50)["valid"])
        # Same physical box, but now a solid cable instead of an empty shell.
        solid = cad(outer, faces)
        event = audit_meshes(m, solid, arms, [m.qpos0], 50)["violation"]
        self.assertEqual(event["fixed"], [True, False])
        self.assertEqual(event["source"], "cad")
        self.assertAlmostEqual(event["depth_mm"], 8, delta=0.01)

    def test_open_leaf_is_a_crossing_not_a_solid(self):
        m, arms = example(mount=True)
        leaf = cad([[-10, -10, 1], [18, -9, 1], [-4, 12, 1]], [[0, 1, 2]])
        out = audit_meshes(m, leaf, arms, [m.qpos0], 50)
        self.assertFalse(out["valid"])
        self.assertTrue(out["violation"]["open_surface"])
        self.assertTrue(out["violation"]["crossing"])
        self.assertEqual(out["open_crossings"], 1)
        self.assertEqual(out["open_surfaces"], 1)
        self.assertTrue(out["hits"][0]["crossing"])
        self.assertEqual(out["max_depth_mm"], 0)
        # Coplanar contact with the upper face is not a transverse crossing.
        touching = cad([[-10, -10, 4], [18, -9, 4], [-4, 12, 4]], [[0, 1, 2]])
        self.assertTrue(audit_meshes(m, touching, arms, [m.qpos0], 50)["valid"])

    def test_depth_at_ellipsoid_pole(self):
        # A radial rescaling by the shortest radius would miss this 1.2 mm entry.
        m = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <geom name="bulb" type="ellipsoid" size=".01 .01 .02"/>
          <body name="robot" pos="0 0 .0193">
            <geom type="box" size=".0005 .0005 .0005" group="2"/>
          </body>
        </worldbody></mujoco>""")
        arms = (SimpleNamespace(link=m.body("robot").id, pads=()),)
        out = audit_meshes(m, None, arms, [m.qpos0], 50)
        self.assertFalse(out["valid"])
        self.assertAlmostEqual(out["max_depth_mm"], 1.2, delta=0.011)

    def test_invalid_data_never_earns_a_pass(self):
        m, arms = example(mount=True)
        with self.assertRaises(ValueError):
            audit_meshes(m, None, arms, [m.qpos0 * np.nan], 50)
        with self.assertRaises(ValueError):
            audit_meshes(m, cad(np.zeros((3, 3)), [[0, 1, 3]]), arms, [m.qpos0], 50)

    def test_batch_boundaries_preserve_first_peak_and_world_coordinates(self):
        from unittest.mock import patch
        from engine.milli_living import mesh_audit

        m, arms = example(table=True)
        q = [[0.04], [0.04], [0.020], [0.020], [0.04], [0.013], [0.04]]
        expected = audit_meshes(m, None, arms, q, 1000)
        with patch.object(mesh_audit, "_BLOCK_BYTES", 400):
            chunked = audit_meshes(m, None, arms, q, 1000)
        self.assertEqual(chunked, expected)
        self.assertEqual(chunked["violation"]["first_frame"], 2)
        self.assertEqual(chunked["violation"]["frame"], 5)

    def test_historical_self_crossings(self):
        # Joint snapshots from the three affected reference episodes. Direct
        # kinematics only: physical guards should prevent reaching these poses.
        examples = (
            (
                "tianji",
                [-2.762555, 1.913310, 2.016954, -0.876204, -1.997056, -0.803463, -1.283904],
                "Link5_R",
                "Link7_R",
            ),
            (
                "ac",
                [-1.192789, 2.219877, 0.793634, 1.425893, -1.039853, -1.570796],
                "base_link",
                "left_link3",
            ),
            (
                "piper",
                [0.898370, 1.659787, -0.584578, -0.383706, 0.679931, -1.026242],
                "base_link",
                "link2",
            ),
        )
        for key, angles, left, right in examples:
            with self.subTest(robot=key):
                m, chains, _ = compile_rig(key)
                arms = tuple(motion.Arm(m, chain) for chain in chains)
                d = mj.MjData(m)
                motion.standby(m, d, key, arms)
                q = d.qpos.copy()
                q[: len(angles)] = angles
                poses = np.vstack((d.qpos, d.qpos, q))
                states = poses.copy()
                out = audit_meshes(m, None, arms, poses, 50)
                np.testing.assert_array_equal(poses, states)
                self.assertFalse(out["valid"])
                hits = [
                    h
                    for h in out["hits"]
                    if h["pair"][0].startswith(left + "/") and h["pair"][1].startswith(right + "/")
                ]
                self.assertTrue(hits)
                self.assertEqual(hits[0]["frame"], 2)
                self.assertEqual(hits[0]["time_s"], 0.04)
                self.assertEqual(hits[0]["kind"], "excluded" if key == "tianji" else "self")


if __name__ == "__main__":
    unittest.main()
