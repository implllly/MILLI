"""Inspect physical cameras on one robot, then try a single motionless command.

    bash milli python examples/everyday.py
    bash milli python examples/everyday.py --arm dual_piper --task zipper --rgb

The first form works with a physics-only install. The second asks for the
actual RGB images and prints their dimensions. No episode files are created.
"""
import argparse
import numpy as np
from milli_sim import environment


def stay(port):
    """Replace this function with your policy. Only the public port is bound."""
    def act(obs):
        assert tuple(obs.get("images", ())) == port.cameras
        for name, pixels in obs.get("images", {}).items():
            print(name, pixels.shape, pixels.dtype)
        gap = obs["target_gripper"]
        q = obs["target_q"].reshape(len(gap), -1)
        return np.column_stack((q, gap)).ravel()
    return act


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--arm", default="piper")
    p.add_argument("--task", default="lens")
    p.add_argument("--rgb", action="store_true")
    p.add_argument("--seed", type=int)
    args = p.parse_args()
    profile = "rgb_proprio" if args.rgb else "proprio"
    with environment("life/" + args.task, arm=args.arm, observation=profile,
                     command="joint", hz=20, horizon=1) as (case, env):
        obs, _ = env.reset(seed=args.seed)
        port = env.interface()
        print("Mounted:", case.cameras, "in this profile:", port.cameras)
        policy = stay(port)
        action = policy(obs)
        _, reward, done, timed_out, _ = env.step(action)
        # The seed, trace and verdict belong to the evaluator.
        print("Seed:", env.manifest["seed"], "action shape:", action.shape)
        print("Reward:", reward, "success:", done, "timeout:", timed_out)


if __name__ == "__main__":
    main()
