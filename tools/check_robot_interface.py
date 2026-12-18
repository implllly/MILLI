"""Exercise the public robot contract on real fixtures, without an RGB runtime.

Run python -m tools.check_robot_interface --all to cover every registered pair.
"""
import argparse
import gc
import json

import numpy as np
from scipy.spatial.transform import Rotation

from engine.milli_robots import resolve
from engine.milli_robots.protocol import COMMANDS, INTERFACE_VERSION
from milli_eval.protocol_v2 import assess, catalog
from milli_sim import environment


def inspect_observation(env, port, obs):
    from milli_link.contract import packet, public

    assert env.observation_space.contains(obs)
    packet(public(port), None, obs, None)
    spec = resolve(port.robot)
    sides = port.active_sides
    dof = spec.dof
    assert port.version == INTERFACE_VERSION
    assert port.mounted_sides == (("left", "right") if spec.dual else ("right",))
    assert obs["q"].shape == (len(sides)*dof,)
    assert obs["finger_q"].shape == (2*len(sides),)
    for i, side in enumerate(sides):
        q = obs["q"].reshape(-1, dof)[i]
        p, matrix = env.forward(q, side)
        tcp = obs["tcp"].reshape(-1, 7)[i]
        np.testing.assert_allclose(p, tcp[:3], atol=1.e-10)
        np.testing.assert_allclose(matrix, Rotation.from_quat(tcp[3:]).as_matrix(), atol=1.e-10)


def probe(name, robot, mode, seed, references):
    with environment(task_id=name, robot=robot, observation="proprio", command=mode,
                     horizon=2, hz=20) as (_, env):
        from precisionbench.catalog import hold

        before, _ = env.reset(seed=seed)
        port = env.interface()
        assert (port.task_id, port.robot, port.action) == (name, robot, mode)
        inspect_observation(env, port, before)
        spec = resolve(robot)
        for side in port.active_sides:
            q = spec.standby[port.mounted_sides.index(side)]
            p, matrix = env.forward(q, side)
            row = np.r_[p, matrix.ravel()]
            expected = references.setdefault((robot, side), row)
            np.testing.assert_allclose(row, expected, atol=1.e-10, rtol=0)

        command = hold(before, mode)
        if mode == "pose_base":
            malformed = command.copy()
            malformed[-5:-1] = 0.
            try:
                env.step(malformed)
            except ValueError:
                pass
            else:
                raise AssertionError("accepted a non-unit quaternion")
            # Construct a reachable absolute command from the previous targets.
            blocks = command.reshape(-1, 8)
            for i, side in enumerate(port.active_sides):
                q = before["target_q"].reshape(-1, spec.dof)[i]
                p, matrix = env.forward(q, side)
                blocks[i, :7] = np.r_[p, Rotation.from_matrix(matrix).as_quat()]
            previous = before
            before, _, terminated, truncated, _ = env.step(command)
            assert not (terminated or truncated)
            np.testing.assert_allclose(before["target_q"], previous["target_q"], atol=1.e-10)
            # A reachable first block must not move if the second block fails.
            command[-8:] = [.78, .78, .78, 0., 0., 0., 1., .02]
            if len(command) == 16:
                command[7] = 0.
            after, reward, terminated, truncated, _ = env.step(command)
            report = env.report()
            assert reward == -1 and terminated and not truncated
            assert report["fault"] == "unreachable_pose" and not report["strict"]
            result = assess(name, report)
            assert not result["unknown"], result["unknown"]
            assert result == assess(name, json.loads(json.dumps(report, allow_nan=False)))
            for key in before:
                np.testing.assert_array_equal(after[key], before[key])
        else:
            # A nonzero target distinguishes a base translation from a tool translation.
            if mode in ("delta_base", "delta_tool"):
                command[0] = .0001
            after, _, terminated, _, _ = env.step(command)
            assert not terminated, env.report()
            inspect_observation(env, port, after)
            if mode == "joint":
                np.testing.assert_array_equal(after["target_q"], before["target_q"])
            else:
                side = port.active_sides[0]
                p, matrix = env.forward(before["target_q"][:spec.dof], side)
                goal, orientation = env.forward(after["target_q"][:spec.dof], side)
                delta = command[:3] if mode == "delta_base" else matrix @ command[:3]
                np.testing.assert_allclose(goal, p + delta, atol=1.e-7, rtol=0)
                np.testing.assert_allclose(orientation, matrix, atol=1.e-6, rtol=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all", action="store_true", help="all registered task and robot pairs")
    parser.add_argument("--domain", choices=("industrial", "everyday"))
    parser.add_argument("--robot")
    parser.add_argument("--commands", nargs="+", choices=COMMANDS, default=["joint", "pose_base"])
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    references, count = {}, 0
    for name, task in catalog().items():
        if args.domain and args.domain != task["domain"]:
            continue
        if not args.all and name not in ("rj45", "usb-c", "m3-drive", "ffc", "lens"):
            continue
        for robot in task["robots"]:
            if args.robot and robot != args.robot:
                continue
            for mode in args.commands:
                gc.collect()
                probe(name, robot, mode, args.seed, references)
            print("passed", name, robot, *args.commands, flush=True)
            count += 1
    if not count:
        parser.error("no matching pairs")
    print("verified", count, "pairs")


if __name__ == "__main__":
    main()
