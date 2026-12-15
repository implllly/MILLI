"""Run from the repository root with ./milli python examples/environment.py"""
from milli_sim import environment

with environment("base/31-ac-n00", observation="proprio", command="joint",
                 language="en", horizon=3) as (case, env):
    from precisionbench.catalog import hold

    obs, info = env.reset(seed=case.seed)
    print(case.key, obs["instruction"])
    print("Observation fields", sorted(obs))
    print("Action shape", env.action_space.shape)
    for _ in range(3):
        obs, reward, terminated, truncated, info = env.step(hold(obs))
        if terminated or truncated:
            break
    print("Final strict verdict after holding still", env.report()["strict"])
