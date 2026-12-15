"""Run with bash milli python examples/random_layouts.py (or milli.cmd python).

A two-command interface diagnostic. No assembly policy or privileged motion.
"""
import numpy as np

from milli_sim import environment


def check(posture, seed):
    with environment(1, arm="ac", observation="proprio", command="joint",
                     hz=20, horizon=2, posture=posture) as (task, env):
        from precisionbench.catalog import hold

        obs, _ = env.reset(seed=seed)
        # Keep the manifest on the evaluator side. Policies only see obs.
        layout = env.manifest
        q0 = obs["q"].copy()
        print(task.task, layout["posture"], "seed", layout["seed"])
        print("Initial joints (rad)", q0.round(4))
        for step in range(2):
            action = hold(obs)
            if step == 0:
                action[0] += 0.00005
            obs, _, terminated, truncated, _ = env.step(action)
            if terminated or truncated:
                break
        print("Strict after two diagnostic actions", env.report()["strict"])
        return layout, q0


if __name__ == "__main__":
    home, initial = check(None, None)
    ready, close = check("ready", home["seed"])
    assert dict(home, posture="ready") == ready
    assert not np.array_equal(initial, close)
    print("Same workpiece and port, different joint starts")
