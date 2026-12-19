"""Check physical guards and independent, mandatory trajectory evidence."""

import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from engine.milli_living.mounts import clear_lead, BENCH_MOUNTS
from engine.milli_living.mesh_audit import audit_meshes
from milli_eval.protocol_v2 import assess
from milli_sim import environment
from tools.build_palm_guards import palm_sections, OUTPUT
from tools.test_protocol_v2 import LENS


class Integrity(unittest.TestCase):
    def test_historical_palm_poses_hit_real_desk_and_physical_rail(self):
        examples = {
            "l5": [0.660512, 2.36862, 1.568831, -1.319105, 1.053668, 1.022056],
            "piper": [0.862004, 2.249402, -0.877673, -1.085631, 1.130372, 1.751843],
            "dual_piper": [
                -0.336084,
                2.362055,
                -1.128803,
                1.278418,
                1.135557,
                2.341573,
            ],
        }
        for robot, q in examples.items():
            with (
                self.subTest(robot=robot),
                environment(
                    task_id="pods",
                    robot=robot,
                    observation="proprio",
                    command="joint",
                    hz=50,
                ) as (_, env),
            ):
                env.reset(seed=17)
                m, d = env.m, env.d
                env.arms[-1].target(d, np.array(q), 0.0062, reset=True)
                mj.mj_forward(m, d)
                desk = m.geom("desk").id
                self.assertTrue(
                    any(
                        desk in pair and any("/palm_" in m.geom(i).name for i in pair)
                        for pair in d.contact.geom
                    )
                )
                audit = audit_meshes(m, env.scene, env.arms, [d.qpos], 50)
                self.assertFalse(audit["valid"])
                self.assertTrue(
                    any(
                        "link6" in h["pair"][0]
                        and h["pair"][1] == "world/desk"
                        and h["depth_mm"] > 8
                        for h in audit["hits"]
                    )
                )

    def test_palm_profiles_track_both_registered_assets(self):
        with np.load(OUTPUT) as assets:
            for robot in ("piper", "dual_piper", "l5"):
                prefix = "l5" if robot == "l5" else "piper"
                sections = list(palm_sections(robot))
                self.assertEqual(len(sections), 7)
                for i, cloud in enumerate(sections):
                    np.testing.assert_allclose(
                        cloud, assets[f"{prefix}_{i}"], atol=1e-9
                    )

    def test_reroute_preserves_lengths_and_connector_tangent(self):
        from shapely import LineString

        p = np.column_stack((-np.arange(20) * 16.0, np.zeros(20), np.zeros(20)))
        start = np.array([300.0, 30.0, 0.0])
        routed = clear_lead(p, np.eye(3), start, 2.0)
        self.assertIsNotNone(routed)
        self.assertGreater(
            LineString((routed + start)[:, :2]).distance(BENCH_MOUNTS), 2.0
        )
        np.testing.assert_allclose(p[:2], routed[:2], atol=1.0e-10)
        np.testing.assert_allclose(
            np.linalg.norm(np.diff(p, axis=0), axis=1),
            np.linalg.norm(np.diff(routed, axis=0), axis=1),
        )

    def test_mesh_proof_cannot_be_replaced_by_the_native_status(self):
        def grade(**fields):
            mesh = dict(LENS["geometry"]["mesh"], **fields)
            report = dict(LENS, geometry=dict(LENS["geometry"], mesh=mesh))
            return assess("lens", report)["strict"]

        for values in (
            dict(frames=1),
            dict(hz=5),
            dict(limit_mm=2.0),
            dict(max_depth_mm=float("nan")),
            dict(scene_parts=0),
            dict(robot_parts=True),
            dict(hits=None),
            dict(open_crossings=False),
        ):
            self.assertEqual(grade(**values), "UNKNOWN")
        for values in (
            dict(valid=False),
            dict(max_depth_mm=1.0001),
            dict(violation={}),
            dict(open_crossings=1),
            dict(hits=[dict(kind="scene", crossing=True, violation=False, depth_mm=0)]),
            dict(hits=[dict(kind="excluded", violation=False, depth_mm=0)]),
        ):
            self.assertEqual(grade(**values), "FAIL")
        self.assertEqual(grade(max_depth_mm=1.0), "PASS")

    def test_slow_control_retains_actual_intermediate_positions(self):
        with environment(
            task_id="lens", robot="panda", observation="proprio", command="joint", hz=5
        ) as (_, env):
            env.reset(seed=4)
            u = env.arms[0].read(env.d).copy()
            u[0] += 0.08
            env.step(u)
            report = env.report()
            mesh = report["geometry"]["mesh"]
            self.assertEqual(mesh["frames"], 11)
            self.assertEqual(mesh["hz"], 50)
            self.assertEqual(report["ticks"], 400)
            self.assertFalse(np.array_equal(env._mesh_frames[0], env._mesh_frames[1]))
            np.testing.assert_array_equal(env._mesh_frames[-1], env.d.qpos)
            mesh["hits"].append({})
            self.assertNotIn({}, env.report()["geometry"]["mesh"]["hits"])

    def test_visual_violation_blocks_reward_and_success(self):
        with environment(
            task_id="lens", robot="panda", observation="proprio", command="joint", hz=50
        ) as (_, env):
            env.reset(seed=4)
            u = env.arms[0].read(env.d).copy()
            failed = dict(valid=False, violation=dict(kind="self", frame=0))
            with (
                patch.object(env.scene, "measure", return_value=dict(success=True)),
                patch.dict(
                    env._mesh_report.__func__.__globals__,
                    audit_meshes=lambda *a: failed,
                ),
            ):
                for _ in range(2):
                    _, reward, done, _, _ = env.step(u)
                    self.assertEqual(reward, 0.0)
                    self.assertFalse(done)
                report = env.report()
                self.assertTrue(report["task_complete"])
                self.assertFalse(report["strict"])
                self.assertFalse(report["geometry"]["valid"])
