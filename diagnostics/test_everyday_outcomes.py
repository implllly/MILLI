"""Native Everyday outcome regressions on synthetic contacts and poses.

Run python -m unittest diagnostics.test_everyday_outcomes. These probes use
the actual observers without inferring dynamical feasibility or motion safety.
"""

from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

import milli_sim
from engine.milli_robots.signals import plain
from milli_eval.v2_everyday import rules
from milli_eval.v2_rules import FAIL, PASS, UNKNOWN, evaluate, validate


def score(name, metrics):
    return evaluate(validate(rules("life/" + name)), plain(metrics))


def leaf_run(leaf, count, contacts, *, damaged=False):
    def link(name):
        return SimpleNamespace(id=int(name.split("/")[0][4:]))

    names = {"leaf0/stem": 0, "leaf0/blade": 5, "sapling/stem": 3, "sapling/soil": 4}
    model = SimpleNamespace(
        equality=link,
        body=lambda name: SimpleNamespace(id=names.get(name, 8)),
        geom_bodyid=np.arange(9),
    )
    data = SimpleNamespace(
        contact=SimpleNamespace(),
        xpos=np.zeros((9, 3)),
        xmat=np.tile(np.eye(3).ravel(), (9, 1)),
        efc_type=np.full(6, int(mj.mjtConstraint.mjCNSTR_EQUALITY)),
        efc_id=np.zeros(6, int),
        efc_force=np.array([0.4, 0.0, 0.0, 0.0, 0.0, 0.0]),
        eq_active=np.ones(count, int),
    )
    leaf.bind(model, data, [SimpleNamespace(pads=pads) for pads in ((1, 2), (6, 7))])
    data.xpos[0] = leaf.attachment
    for i in range(1, 105):
        # 0.4 N for 6 ms, then move the detached leaf 40 mm and hold it.
        pads = contacts.get(i, (1, 2))
        data.contact.geom = np.array([(0, p) for p in pads], int).reshape(-1, 2)
        data.contact.frame = np.array([[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]])[: len(pads)]
        if i > 3:
            data.efc_force[:] = 0
            data.xpos[0, 0] = leaf.attachment[0] + 0.04
        if damaged and i == 5:
            data.xmat[4, 8] = 0.85
        else:
            data.xmat[4, 8] = 1.0
        out = leaf.measure(model, data, 0.002)
    return plain(out)


class EverydayOutcomes(unittest.TestCase):
    def test_leaf_control_not_a_single_frame(self):
        with milli_sim.session():
            from milli_living.yellow_leaf import ORGANS, YellowLeaf

            leaf = YellowLeaf(17)
            for contacts, expected in (
                ({}, PASS),
                ({3: (1,)}, PASS),
                ({4: ()}, PASS),
                ({3: ()}, FAIL),
                ({3: (1,), 4: (1,)}, FAIL),
                ({2: (), 3: (1,)}, FAIL),
                ({3: (1,), 4: (6, 7)}, FAIL),
            ):
                with self.subTest(contacts=contacts):
                    out = leaf_run(leaf, len(ORGANS), contacts)
                    self.assertTrue(out["detached"])
                    self.assertGreater(out["root_gap_mm"], 35.0)
                    self.assertEqual(out["success"], expected == PASS)
                    self.assertEqual(score("yellow-leaf", out)["strict"], expected)
            damaged = leaf_run(leaf, len(ORGANS), {3: (1,)}, damaged=True)
            result = score("yellow-leaf", damaged)
            self.assertFalse(damaged["success"])
            self.assertEqual(result["functional"], PASS)
            self.assertEqual(result["failed"], ["damaged"])

    def test_legacy_leaf_cannot_infer_control(self):
        old = dict(detached=True, root_gap_mm=40.0, held_s=0.16, damaged=False)
        self.assertEqual(score("yellow-leaf", dict(old, grasped_at_rupture=True))["strict"], PASS)
        for patch in ({}, dict(grasped_at_rupture=False), dict(controlled_detachment=1)):
            self.assertEqual(score("yellow-leaf", {**old, **patch})["strict"], UNKNOWN)

    def test_product_events_between_commands(self):
        with milli_sim.session():
            from milli_living import task

            for key in ("mac-usb", "mac-mag", "p52", "x230", "jotter", "jotter-change"):
                scene = task("life/" + key).scene(17)
                for event in (True, False):
                    with self.subTest(key=key, event=event):
                        out = self.product_run(scene, event)
                        self.assertEqual(out["success"], event)
                        self.assertEqual(score(key, out)["strict"], PASS if event else FAIL)

    @staticmethod
    def product_run(scene, event):
        # A pickup entirely between two 20 Hz control endpoints. In the
        # negative exchange case only the old shaft's withdrawal is missing.
        names = [scene.part, scene.mate, "spent"]
        bodies = {
            name: SimpleNamespace(id=i, xpos=np.zeros(3), xmat=np.eye(3).ravel())
            for i, name in enumerate(names)
        }
        model = SimpleNamespace(
            body=bodies.__getitem__,
            geom_bodyid=np.arange(5),
            body_weldid=np.arange(5),
            joint=lambda name: SimpleNamespace(qposadr=[0]),
        )
        data = SimpleNamespace(body=bodies.__getitem__, contact=[])
        scene.object_roots = names
        scene.bind(model, data, [SimpleNamespace(pads=(3, 4))])
        data.contact = SimpleNamespace(geom=np.zeros((0, 2), int))
        part, mate, spent = bodies.values()
        part.xpos[0] = -0.05
        scene.measure(model, data, 0.0)
        if scene.key == "jotter-change":
            data.contact.geom = np.array([[2, 3], [2, 4]])
            scene.on_contact(model, data)
            spent.xpos[0] = 0.082
            if event:
                scene.on_contact(model, data)
            spent.xpos[0] = 0.09
        if event or scene.key == "jotter-change":
            data.contact.geom = np.array([[0, 3], [0, 4]])
            part.xpos[2] = 0.007
            scene.on_contact(model, data)
        data.contact.geom = np.zeros((0, 2), int)
        part.xpos[:] = mate.xpos
        if scene.part == "plug":
            part.xpos[0] = scene.dim["usable_depth"] / 1000.0
        for _ in range(5):
            out = scene.measure(model, data, 0.05)
        return out

    def test_change_refill_independent_settling(self):
        with milli_sim.session():
            from milli_living.refill import ChangeRefill, FRONT, HALF

            scene = ChangeRefill(17)
            bodies = {
                name: SimpleNamespace(id=i, xpos=np.zeros(3), xmat=np.eye(3).ravel())
                for i, name in enumerate(("barrel", "cartridge", "spent"))
            }
            model = SimpleNamespace(
                body=bodies.__getitem__,
                geom_bodyid=np.arange(6),
                body_weldid=np.arange(6),
                joint=lambda name: SimpleNamespace(dofadr=[0]),
                geom=lambda name: SimpleNamespace(id=5),
            )
            data = SimpleNamespace(
                body=bodies.__getitem__, qvel=np.zeros(6), contact=SimpleNamespace()
            )
            scene.bind(model, data, [SimpleNamespace(pads=(3, 4))])
            new, old = bodies["cartridge"], bodies["spent"]
            old.xpos[0] = 0.001 * HALF
            new.xpos[1] = 0.1
            data.contact.geom = np.array([[2, 3], [2, 4]])
            scene.measure(model, data, 0.002)
            old.xpos[0] = 0.001 * (HALF + FRONT + 5.0)
            data.contact.geom = np.array([[2, 5], [1, 3], [1, 4]])
            old.xpos[1] = 0.005
            scene.measure(model, data, 0.002)
            # The old shaft has not yet rested for 120 ms.
            new.xpos[1] = 0.0
            for depth in (5.0, 50.0):
                new.xpos[0] = 0.001 * (FRONT + HALF - depth)
                scene.on_contact(model, data)
            new.xpos[0] = 0.001 * (FRONT - HALF)
            data.contact.geom = np.array([[2, 5]])
            out = scene.measure(model, data, 0.002)
            self.assertTrue(out["fed"])
            self.assertFalse(out["put_aside"])
            for _ in range(90):
                out = scene.measure(model, data, 0.002)
            self.assertTrue(out["success"])
            self.assertEqual(score("change-refill", out)["strict"], PASS)
            # Picking the old shaft up again invalidates only its own rest.
            data.contact.geom = np.array([[2, 3], [2, 4]])
            out = scene.measure(model, data, 0.002)
            self.assertFalse(out["success"])
            self.assertEqual(out["spent_stable_s"], 0.0)
            self.assertGreater(out["stable_s"], 0.18)
            self.assertEqual(score("change-refill", out)["strict"], FAIL)

    def test_safety_veto_does_not_supply_a_functional_timer(self):
        for task, metrics in (
            ("laptop-usbc", dict(lifted=True, seated=True, released=True, damaged=True)),
            ("laptop-power", dict(lifted=True, seated=True, released=True, damaged=True)),
            ("door-key", dict(seated=True, unlocked=True, swing_deg=12.0, forced=True)),
            ("lockbox", dict(inserted=True, unlocked=True, lid_deg=20.0, bypass=True)),
            ("shirt-button", dict(through=True, retained=True, released=True, damaged=True, peak_spread_mm=[6.2, 0.])),
        ):
            with self.subTest(task=task):
                legacy = score(task, dict(metrics, stable_s=0.0))
                self.assertEqual(legacy["strict"], FAIL)
                self.assertEqual(legacy["functional"], UNKNOWN)
                for s, result in ((0.0, FAIL), (0.3, PASS)):
                    current = score(task, dict(metrics, stable_s=s, dwell_basis="functional"))
                    self.assertEqual(current["strict"], FAIL)
                    self.assertEqual(current["functional"], result)

    def test_slider_alone_cannot_count_as_engagement(self):
        fields = dict(slider_mm=130.0, inserted=False, n_closed=0, released=True, stable_s=0.2)
        result = score("zipper", fields)
        self.assertEqual(result["strict"], FAIL)
        self.assertIn("slider_mm", result["not_reached"])
        self.assertIn("n_closed", result["failed"])

    def test_diagnostic_is_neither_required_nor_sufficient(self):
        for task, out, diagnostic, required in (
            (
                "keycap",
                dict(
                    seated=True,
                    pressed=True,
                    returned=True,
                    released=True,
                    grounded=True,
                    stable_s=0.18,
                ),
                "lifted",
                "pressed",
            ),
            (
                "zipper",
                dict(inserted=True, n_closed=18, slider_mm=129.0, released=True, stable_s=0.18),
                "moved_slider",
                "inserted",
            ),
            (
                "lockbox",
                dict(inserted=True, unlocked=True, lid_deg=20.0, bypass=False, stable_s=0.13),
                "lid_held",
                "unlocked",
            ),
            (
                "ear-tip",
                dict(seated=True, crossed=[True, True], withdrawn=True, stable_s=0.2),
                "entered",
                "seated",
            ),
        ):
            with self.subTest(task=task):
                self.assertEqual(score(task, out)["strict"], PASS)
                self.assertEqual(score(task, {**out, diagnostic: False})["strict"], PASS)
                invalid = {**out, diagnostic: True, required: False}
                self.assertEqual(score(task, invalid)["strict"], FAIL)


if __name__ == "__main__":
    unittest.main()
