"""Release checks with contact pairs on the actual mounted task models."""

from types import SimpleNamespace
import unittest

import numpy as np

from engine.milli_living.finger_contact import finger_bodies
from milli_sim import environment


class Contacts:
    """Substitute isolated contact pairs; keep the scene's real transforms and IDs."""

    def __init__(self, data, pairs):
        self.data = data
        self.ncon = len(pairs)
        self.contact = SimpleNamespace(
            geom=np.array(pairs, dtype=int).reshape(-1, 2), dist=np.zeros(self.ncon)
        )

    def __getattr__(self, name):
        return getattr(self.data, name)


def shape(m, name):
    i = m.body(name).id
    return np.flatnonzero((m.geom_bodyid == i) & (m.geom_group == 3))[0]


def inspect(env, pairs):
    return env.scene.measure(env.m, Contacts(env.d, pairs), 0.002)


class GuardRelease(unittest.TestCase):
    def test_only_the_welded_shell_blocks_release(self):
        targets = {
            "lens": "lens",
            "earbuds": "lid",
            "bottle": "bottle",
            "stapler": "staples",
            "lint-filter": "filter",
            "zipper": "@slider/pull",
            "keycap": "keycap",
            "laptop-usbc": "lead",
            "laptop-power": "lead",
            "remote": "aa1",
            "zip-bag": "seam/0",
            "shirt-button": "button",
            "ear-tip": "sleeve",
            "refill": "cartridge",
            "change-refill": "barrel",
            "mac-usb": "plug",
            "jotter": "cartridge",
            "pods": "tip",
            "cabinet": "key",
        }
        for name, target in targets.items():
            with (
                self.subTest(task=name),
                environment(task_id=name, robot="l5", observation="proprio") as (
                    _,
                    env,
                ),
            ):
                env.reset(seed=17)
                m = env.m
                g = (
                    m.geom(target[1:]).id
                    if target.startswith("@")
                    else shape(m, target)
                )
                guards = [shape(m, k + "/guard") for k in ("link7", "link8")]
                self.assertTrue(inspect(env, [])["released"])
                metrics = inspect(env, [(g, guards[0]), (guards[1], g)])
                self.assertFalse(metrics["released"])
                for flag in ("gripped", "pressed", "captured_pin", "picked", "touched"):
                    if flag in metrics:
                        self.assertFalse(metrics[flag], flag)
                self.assertTrue(inspect(env, [])["released"])

    def test_guards_cannot_complete_a_two_pad_grip(self):
        with environment(
            task_id="mac-usb", robot="dual_piper", observation="proprio"
        ) as (_, env):
            env.reset(seed=17)
            m = env.m
            plug = shape(m, "plug")
            env.d.body("plug").xpos[2] += 0.03
            tip = m.geom("L/link7/pad_tip").id
            guard = shape(m, "L/link8/guard")
            metrics = inspect(env, [(tip, plug), (plug, guard)])
            self.assertFalse(metrics["released"])
            self.assertFalse(metrics["gripped"])
            self.assertFalse(metrics["lifted"])
            np.testing.assert_array_equal(metrics["touch"], [1, 0])
            actual = inspect(env, [(tip, plug), (plug, m.geom("L/link8/pad_inner").id)])
            self.assertTrue(actual["gripped"])
            self.assertTrue(actual["lifted"])

    def test_spent_refill_still_supported(self):
        with environment(
            task_id="jotter-change", robot="piper", observation="proprio"
        ) as (_, env):
            env.reset(seed=17)
            s = env.scene
            s.spent_free = s.spent_pinched = True
            env.d.body("spent").xpos[2] += 0.25
            pair = (shape(env.m, "spent"), shape(env.m, "link7/guard"))
            self.assertFalse(inspect(env, [pair])["old_removed"])
            self.assertTrue(inspect(env, [])["old_removed"])

    def test_neighbor_touch_is_not_a_press(self):
        with environment(task_id="keycap", robot="l5", observation="proprio") as (
            _,
            env,
        ):
            env.reset(seed=17)
            m, s = env.m, env.scene
            env.d.body("keycap").xpos[2] += 0.02
            guard = shape(m, "link7/guard")
            report = inspect(
                env, [(next(iter(s.neighbors)), guard), (guard, shape(m, "keycap"))]
            )
            self.assertTrue(report["pad_touched_neighbor"])
            self.assertFalse(report["lifted"])
            self.assertFalse(report["pressed"])

    def test_no_shell(self):
        with environment(task_id="jotter", robot="ac", observation="proprio") as (
            _,
            env,
        ):
            env.reset(seed=17)
            m = env.m
            self.assertEqual(finger_bodies(m, env.arms), set(env.scene.padset))
            self.assertFalse(finger_bodies(m, env.arms, guards_only=True))
            self.assertTrue(inspect(env, [])["released"])


if __name__ == "__main__":
    unittest.main()
