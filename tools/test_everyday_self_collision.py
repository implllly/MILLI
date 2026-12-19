"""Real-model self-contact tests. Run python -m tools.test_everyday_self_collision."""

import unittest

import mujoco as mj
import numpy as np

from engine.milli_living.collision import CollisionMonitor
from engine.milli_living.roster import compile_rig
from engine.milli_robots import motion, rig
from milli_sim import environment

# Joint-limit respecting, deliberately intersecting configurations for a static
# collision query. These are not control targets, trajectories or home poses.
_PIPER = (0.0, 1.76, -0.16, 0.23, 1.15, 2.15)
_FOLDED = {
    "ac": (0.12, 2.03, 0.36, -1.56, -0.16, 0.70),
    "piper": _PIPER,
    "dual_piper": _PIPER,
    "l5": (0.0, 0.19, 0.45, -1.47, -0.65, 2.43),
    "panda": (0.0, -1.14, -2.74, -2.94, -0.32, 0.42, -1.16),
    "tianji": (0.0, -1.29, -0.07, -2.53, 1.33, -1.01, 1.55),
}


class EverydaySelfCollision(unittest.TestCase):
    def test_gripper_travel_and_wrist_camera(self):
        for key, folded in _FOLDED.items():
            with self.subTest(robot=key):
                m, chains, _ = compile_rig(key)
                d = mj.MjData(m)
                arms = [motion.Arm(m, chain) for chain in chains]
                for balcony in (False, True):
                    for gap in (0.0, 0.01, 0.054, arms[0].chain.gap_max):
                        motion.standby(m, d, key, arms, gap=gap, balcony=balcony)
                        # The L5 tip faces can just touch at commanded zero.
                        for c in d.contact:
                            self.assertEqual(gap, 0.0)
                            self.assertGreaterEqual(c.dist, -1.0e-7)
                            bodies = set(m.body_weldid[m.geom_bodyid[c.geom]])
                            self.assertIn(bodies, [set(a.pads) for a in arms])

                arm = arms[-1]
                self.assertEqual(arm.side, "right")
                self.assertTrue(np.all((arm.low <= folded) & (folded <= arm.high)))
                arm.target(d, folded, 0.054, reset=True)
                mj.mj_forward(m, d)
                camera = m.geom("right_housing_collision").id
                shoulder = m.jnt_bodyid[arm.joints[0]]
                self.assertTrue(
                    any(
                        camera in c.geom and shoulder in m.geom_bodyid[c.geom]
                        for c in d.contact
                    )
                )

    def test_maximum_opening_to_closed_and_external_pressure(self):
        for key in _FOLDED:
            with self.subTest(robot=key):
                m, chains, _ = compile_rig(key)
                d = mj.MjData(m)
                arms = [motion.Arm(m, chain) for chain in chains]
                motion.standby(m, d, key, arms, gap=chains[0].gap_max)
                monitor = CollisionMonitor(m, d, arms, None)
                command = [(a.read(d)[:-1], 0.0) for a in arms]

                def check_gap(m, d):
                    monitor.substep(m, d)
                    for a in arms:
                        self.assertGreater(a.read(d)[-1], -0.001)

                # One full closing stroke at 50 Hz, then hold, checking all
                # 2 kHz physics steps for overshoot even if masks regress.
                for _ in range(5):
                    motion.advance(m, d, arms, command, 40, on_contact=check_gap)
                self.assertEqual(monitor.steps, 200)
                for a in arms:
                    self.assertLess(a.read(d)[-1], 0.002)
                    # A grasped handle can compress closed jaws. Apply 12 N
                    # to each slide towards its counterpart.
                    force = 12 if a.chain.reverse else -12
                    d.qfrc_applied[a.dofs[-2:]] = [force, a.chain.sign * force]

                seen = set()
                for _ in range(200):
                    mj.mj_step(m, d)
                    check_gap(m, d)
                    for c in d.contact:
                        seen.add(tuple(sorted(m.body_weldid[m.geom_bodyid[c.geom]])))
                self.assertSetEqual(seen, {tuple(sorted(a.pads)) for a in arms})
                self.assertEqual(monitor.self_steps, 0)
                self.assertTrue(monitor.valid, monitor.violation)
                self.assertFalse(d.warning.number.any())

    def test_normal_control_stops_before_camera_enters_shoulder(self):
        # The original sweep now reaches the newly modelled plinth first.
        # Also approach from outside it to exercise same-arm contact directly.
        self._check_sweep(
            [0.11824, 2.0325299, 0.36472735, -1.566, -0.16253168, 0.69671738],
            ("plinth/1", "right_pad2"),
        )
        self._check_sweep(
            [-0.12664, 1.6561, 0.005, -1.438, 0.09798, 0.5452],
            ("guard_right_link12", "guard_right_link16"),
        )

    def _check_sweep(self, target, pair):
        with environment(task_id="lens", robot="ac", observation="proprio") as (_, env):
            obs, _ = env.reset(seed=0)
            start = obs["target_q"][-6:]
            target = np.asarray(target)
            action = np.column_stack(
                (obs["target_q"].reshape(2, 6), obs["target_gripper"])
            ).ravel()
            m, d = env.m, env.d
            camera = m.geom("right_housing_collision").id
            shoulder = m.geom("guard_right_link11").id
            blocked = False
            wanted = {m.geom(i).id for i in pair}
            for frame in range(1, 51):
                x = min(1.0, frame / 40)
                action[-7:-1] = start + x * x * (3 - 2 * x) * (target - start)
                env.step(action)
                blocked |= any(set(c.geom) == wanted for c in d.contact)
                self.assertGreater(
                    mj.mj_geomDistance(m, d, camera, shoulder, 1.0, None), 0.0
                )
            self.assertTrue(blocked)
            self.assertFalse(d.warning.number.any())

        # The public industrial assembly should retain its original contact policy.
        root, _, _, _ = rig.base("ac")
        camera = root.find(".//geom[@name='right_housing_collision']")
        self.assertEqual(int(camera.get("conaffinity")) & rig.RIGHT, 0)


if __name__ == "__main__":
    unittest.main()
