"""Regression checks for the reversible MagSafe field and the unmodified release gate."""

from pathlib import Path
import sys
import unittest

import mujoco as mj
import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import milli_sim


class MagSafeField(unittest.TestCase):
    def setUp(self):
        with milli_sim.session():
            from milli_living.magsafe import MagSafe3

            self.m = mj.MjModel.from_xml_string("""
                <mujoco>
                  <option timestep=".0005" gravity="0 0 0" integrator="implicitfast"/>
                  <worldbody>
                    <body name="computer">
                      <freejoint name="free/computer"/>
                      <inertial pos=".15 .08 .01" mass="1.6" diaginertia=".01 .02 .03"/>
                    </body>
                    <body name="plug">
                      <freejoint name="free/plug"/>
                      <inertial pos="-.01 0 0" mass=".0087" diaginertia="1e-6 2e-6 2e-6"/>
                    </body>
                  </worldbody>
                </mujoco>
            """)
            self.d = mj.MjData(self.m)
            self.field = MagSafe3(self.m)

    def pose(self, depth=1.226, side=0, height=0, roll=0, yaw=0):
        joint = self.d.joint("free/plug")
        joint.qpos[:3] = np.array([depth, side, height]) * 0.001
        mj.mju_euler2Quat(joint.qpos[3:], np.deg2rad([roll, 0.0, yaw]), "xyz")
        mj.mj_forward(self.m, self.d)
        return self.field.wrenches(self.m, self.d)

    def test_finite_range_and_reversal(self):
        self.assertAlmostEqual(self.pose()[0, 0], 18.632635)
        self.assertTrue(
            np.all(np.diff([self.pose(1.226 - r)[0, 0] for r in range(7)]) < 0)
        )
        for depth in (1.226, 0.5, -0.5, -4.0):
            np.testing.assert_allclose(
                self.pose(depth), self.pose(depth, roll=180), atol=1e-12
            )
        for offset in (6, 12, 50):
            np.testing.assert_array_equal(self.pose(1.226 - offset), 0)
        np.testing.assert_array_equal(self.pose(roll=90), 0)
        np.testing.assert_array_equal(self.pose(side=12.2), 0)

    def test_equal_and_opposite_about_common_origin(self):
        wrench = self.pose(0.92, 0.25, -0.12, 2, 4)
        self.assertLess(wrench[0, 1], 0)
        self.assertGreater(wrench[0, 2], 0)
        np.testing.assert_allclose(wrench[:, :3].sum(axis=0), 0, atol=1e-13)
        torque = wrench[:, 3:] + np.cross(self.d.xipos[self.field.ids], wrench[:, :3])
        np.testing.assert_allclose(torque.sum(axis=0), 0, atol=1e-13)
        # A positive yaw should restore rather than increase yaw about the tip.
        w = self.pose(yaw=4)[0]
        i = self.field.ids[0]
        self.assertLess(
            (w[3:] + np.cross(self.d.xipos[i] - self.d.xpos[i], w[:3]))[2], 0
        )

    def test_refined_steps_keep_time_and_external_loads(self):
        self.pose(0.4)
        self.d.xfrc_applied[self.field.ids, 0] = [-0.1, 0.1]
        saved = self.d.xfrc_applied.copy()
        stamps = []
        self.field.intermediate = lambda m, d: stamps.append(d.time)
        self.field.step(self.m, self.d, 1)
        self.assertEqual(len(stamps), 7)
        self.assertAlmostEqual(self.d.time, 0.0005)
        self.assertEqual(self.m.opt.timestep, 0.0005)
        self.assertGreater(self.d.joint("free/plug").qvel[0], 0)
        self.assertLess(self.d.joint("free/computer").qvel[0], 0)
        np.testing.assert_array_equal(self.d.xfrc_applied, saved)

        def interrupt(m, d):
            raise RuntimeError("observer interrupted")

        self.field.intermediate = interrupt
        with self.assertRaisesRegex(RuntimeError, "observer interrupted"):
            self.field.step(self.m, self.d, 1)
        np.testing.assert_array_equal(self.d.xfrc_applied, saved)
        self.assertEqual(self.m.opt.timestep, 0.0005)


class MagSafeTask(unittest.TestCase):
    def test_capture_and_dwell_are_independent(self):
        with milli_sim.environment(
            task_id="mac-mag",
            robot="piper",
            observation="proprio",
            command="joint",
            hz=50,
        ) as (_, e):
            e.reset(seed=17)
            m, d, s = e.m, e.d, e.scene
            self.assertAlmostEqual(d.time, 0.3)
            self.assertEqual(e.manifest["magnetic_field"], s.magnet.profile)
            self.assertTrue(s.control_sampled)
            self.assertEqual(
                len([i for i in range(m.nbody) if m.body(i).name.startswith("cord")]),
                19,
            )
            plug, port = d.joint("free/plug"), d.joint("free/computer")
            plug.qpos[:] = port.qpos
            plug.qpos[:3] += d.body("computer").xmat.reshape(3, 3)[:, 0] * 0.00022
            plug.qvel[:] = 0
            mj.mj_forward(m, d)
            s.magnet.step(m, d, 160)
            mj.mj_forward(m, d)
            r = s.measure(m, d, 0.30)
            self.assertAlmostEqual(r["depth_mm"], 1.226, delta=0.02)
            self.assertTrue(r["released"])
            self.assertFalse(r["success"])
            self.assertFalse(r["lifted"])
            self.assertEqual(r["hold_s"], 0.0)
            # Only this isolated gate test supplies the prior lift event.
            s.counters.update(gripped=True, lifted=True)
            for _ in range(11):
                self.assertFalse(s.measure(m, d, 0.02)["success"])
            self.assertTrue(s.measure(m, d, 0.02)["success"])
            d.body("plug").xpos[:] += (
                d.body("computer").xmat.reshape(3, 3)[:, 1] * 0.0004
            )
            self.assertEqual(s.measure(m, d, 0.02)["hold_s"], 0.0)
            self.assertFalse(s.measure(m, d, 0.30)["success"])


if __name__ == "__main__":
    unittest.main()
