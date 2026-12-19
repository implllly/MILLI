"""Native Everyday dwell and contact checks. Run python -m unittest tools.test_product_retention."""

from contextlib import contextmanager
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import milli_sim
from engine.milli_robots.motion import interpolate
from engine.milli_robots.signals import plain
from milli_eval.v2_everyday import rules
from milli_eval.v2_rules import FAIL, PASS, evaluate, validate


@contextmanager
def product(name):
    with milli_sim.session():
        from milli_living import task

        env = task("life/" + name).open("proprio")
        try:
            env.reset(seed=17)
            yield env.scene, env.m, env.d
        finally:
            env.close()


class ProductRetention(unittest.TestCase):
    def check_result(self, scene, metrics, expected):
        self.assertIs(metrics["success"], expected)
        result = evaluate(validate(rules("life/" + scene.key)), plain(metrics))
        self.assertEqual(result["strict"], PASS if expected else FAIL, result)

    def test_connectors_and_refills_keep_control_period_credit(self):
        for name in ("mac-usb", "jotter"):
            with self.subTest(name=name), product(name) as (s, m, d):
                self.assertTrue(s.control_sampled)
                self.assertFalse(hasattr(s, "on_contact"))
                s.counters.update(gripped=True, lifted=True)
                part, mate = d.body(s.part), d.body(s.mate)
                part.xmat[:] = mate.xmat
                depth = s.dim["usable_depth"] if name == "mac-usb" else 0.0
                part.xpos[:] = mate.xpos + mate.xmat.reshape(3, 3)[:, 0] * depth / 1000
                self.assertEqual(s.measure(m, d, 0.05)["hold_s"], 0.05)

    def test_valid_turn_then_open_with_key_withdrawn(self):
        for name in ("cabinet", "chest"):
            with self.subTest(name=name), product(name) as (s, m, d):
                self.assertFalse(s.control_sampled)
                s.counters["lifted"] = True
                d.joint("joint/rotor").qpos[0] = np.deg2rad(80.0)
                self.assertFalse(s.measure(m, d, 0.002)["turned"])
                key, lock = d.body("key"), d.body("lock")
                key.xmat[:] = lock.xmat
                key.xpos[:] = lock.xpos + lock.xmat.reshape(3, 3)[:, 0] * s.dim["shoulder"] / 1000
                self.assertTrue(s.measure(m, d, 0.002)["turned"])
                key.xpos[:] = lock.xpos
                d.qpos[s.hinge] = np.deg2rad(40.0)
                self.assertEqual(s.measure(m, d, 0.002)["open_hold_s"], 0.0)
                d.time += 0.298
                self.check_result(s, s.measure(m, d, 0.002), False)
                d.qpos[s.hinge] = np.deg2rad(39.999)
                s.on_contact(m, d)
                d.qpos[s.hinge] = np.deg2rad(40.0)
                d.time += 0.002
                self.assertEqual(s.measure(m, d, 0.002)["open_hold_s"], 0.0)
                d.time += 0.3
                self.check_result(s, s.measure(m, d, 0.002), True)

    def test_partial_exit_return_and_desk_contact(self):
        for name, item, axis in (("cabinet-stocked", "journal", 0), ("chest-stocked", "bangle", 2)):
            with self.subTest(name=name), product(name) as (s, m, d):
                guard = s.contents
                R = d.xmat[guard.frame].reshape(3, 3)
                q = d.joint("free/" + item).qpos
                original = q.copy()
                local = R.T @ (q[:3] - d.xpos[guard.frame])
                direction = -1 if axis == 0 else 1
                for distance, remains in ((0.001, True), (0.3, False)):
                    # Move the center beyond the opening. Part of the solid
                    # still intersects the cavity on the first sample only.
                    local[axis] = guard.center[axis] + direction * (guard.half[axis] + distance)
                    q[:3] = d.xpos[guard.frame] + R @ local
                    mj.mj_forward(m, d)
                    s.on_contact(m, d)
                    self.assertEqual(guard.retained[0], remains)
                q[:] = original
                mj.mj_forward(m, d)
                self.assertFalse(s.measure(m, d, 0.002)["contents_retained"][0])
                self.assertTrue(guard.off_desk.all())

                q[:3] = [0.2, 0.33, 0.001]
                mj.mj_forward(m, d)
                s.on_contact(m, d)
                q[:] = original
                mj.mj_forward(m, d)
                s.counters.update(mated=True, turned=True)
                d.qpos[s.hinge] = np.deg2rad(41.0)
                s.measure(m, d, 0.002)
                d.time += 0.3
                metrics = s.measure(m, d, 0.002)
                self.assertFalse(metrics["contents_off_desk"][0])
                self.assertEqual(metrics["open_hold_s"], 0.3)
                self.check_result(s, metrics, False)

    def test_suspension_clock_and_tip_contacts(self):
        with product("pods") as (s, m, data):
            self.assertFalse(s.control_sampled)
            bud, tip = data.body("bud"), data.body("tip")
            bud.xpos[2] += 0.05
            tip.xmat[:] = bud.xmat
            tip.xpos[:] = bud.xpos

            def geom(body):
                return m.body_geomadr[body]

            pairs = [[geom(bud.id), geom(p)] for p in s.padset[:2]]
            pairs.append([geom(tip.id), geom(bud.id)])
            d = SimpleNamespace(
                body=data.body,
                joint=data.joint,
                time=data.time,
                contact=SimpleNamespace(geom=np.array(pairs)),
            )
            for hz in (5, 20, 50, 400, 1000):
                with self.subTest(hz=hz):
                    d.contact.geom = np.array(pairs + [[m.geom("desk").id, geom(m.body("tab_A").id)]])
                    s.on_contact(m, d)
                    self.assertIsNone(s.hold_since)
                    d.contact.geom = np.array(pairs)
                    self.assertEqual(s.measure(m, d, 1 / hz)["hold_s"], 0.0)
                    t0 = d.time
                    while d.time - t0 < 0.24 - 1e-10:
                        for _, n in interpolate(0.0, 0.0, 2000 // hz, 0.0005):
                            d.time += n * 0.0005
                            metrics = s.measure(m, d, n * 0.0005)
                            if metrics["success"]:
                                break
                    self.assertEqual(metrics["hold_s"], 0.24)
                    self.check_result(s, metrics, True)
            # Break one gate for a single 0.5 ms step strictly between samples.
            original = tip.xpos.copy()
            for reason in ("tab_A", "tab_B", "axial", "grip"):
                with self.subTest(interruption=reason):
                    if reason.startswith("tab"):
                        d.joint("joint/" + reason).qpos[0] = 0.0001
                    elif reason == "axial":
                        tip.xpos[:] += bud.xmat.reshape(3, 3)[:, 0] * 0.00033
                    else:
                        d.contact.geom = np.array(pairs[1:])
                    d.time += 0.0005
                    s.on_contact(m, d)
                    self.assertIsNone(s.hold_since)
                    tip.xpos[:] = original
                    d.contact.geom = np.array(pairs)
                    for tab in ("tab_A", "tab_B"):
                        d.joint("joint/" + tab).qpos[0] = 0.0
                    d.time += 0.0015
                    self.assertEqual(s.measure(m, d, 0.002)["hold_s"], 0.0)
                    self.assertIsNotNone(s.hold_since)
            d.contact.geom = np.array(pairs + [[geom(tip.id), m.geom("desk").id]])
            metrics = s.measure(m, d, 0.002)
            self.assertFalse(metrics["no_external_contact"])
            self.assertEqual(metrics["hold_s"], 0.0)
            self.check_result(s, metrics, False)


if __name__ == "__main__":
    unittest.main()
