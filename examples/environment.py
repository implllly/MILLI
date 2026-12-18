"""Run python -m examples.environment from the installed repository root."""
import numpy as np

from milli_sim import environment


def hold(observation):
    openings = observation["target_gripper"]
    joints = observation["target_q"].reshape(len(openings), -1)
    return np.column_stack((joints, openings)).ravel()


def run(task_id):
    with environment(task_id=task_id, robot="ac", observation="proprio",
                     command="joint", horizon=3) as (_, env):
        obs, _ = env.reset(seed=0)
        port = env.interface()
        print(port.version, port.task_id, port.robot, port.active_sides, env.action_space.shape)
        for side, q in zip(port.active_sides, np.split(obs["q"], len(port.active_sides)), strict=True):
            xyz, _ = env.forward(q, side)
            print(side, "TCP in base (m)", xyz)
        for _ in range(port.horizon):
            obs, reward, terminated, truncated, _ = env.step(hold(obs))
            if terminated or truncated:
                break
        print("Final strict verdict after holding still", env.report()["strict"])


if __name__ == "__main__":
    for task in ("rj45", "lens"):
        run(task)
