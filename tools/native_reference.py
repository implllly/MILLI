"""Cross-platform execution of archived commands, separate from byte-exact audit."""

import json

import numpy as np


def execute(tape, output):
    """Re-simulate from the recorded seed. Never borrow the archived verdict.

    The caller verifies the complete source NPZ against the release inventory.
    Audit the new native trace with the unmodified exact replay implementation.
    """
    from precisionbench import core, replay
    from precisionbench.longform import LongProtocol

    with np.load(tape, allow_pickle=False) as data:
        src = json.loads(str(data["report"]))
        actions = data["actions"]
        old_obs = data["observations"]
        old_rewards = data["rewards"]
    n = src["steps"]
    if n < 1 or len(actions) != n or core.hash_array(actions) != src["action_sha256"]:
        raise ValueError("Invalid reference actions")
    if (old_obs.shape != (n+1,) or old_rewards.shape != (n,)
            or core.fingerprint(tuple(map(str, old_obs))) != src["observation_chain"]):
        raise ValueError("Invalid reference observations or rewards")
    spec = src["config"]
    options = dict(spec["protocol"])
    options["cameras"] = tuple(options["cameras"])
    protocol = LongProtocol if spec.get("timer") == "long-1" else core.ProtocolSpec
    env = core.make(spec["task"], protocol(**options), **spec["options"])
    try:
        obs, _ = env.reset(seed=src["seed"])
        obs_hashes = [core.fingerprint(obs)]
        rewards = []
        for action in actions:
            obs, value, done, timeout, _ = env.step(action.copy())
            obs_hashes.append(core.fingerprint(obs))
            rewards.append(float(value))
            if done or timeout:
                break
        else:
            raise RuntimeError("Recorded actions ended before a native terminal verdict")
        count = len(rewards)
        used = actions[:count]
        report = dict(seed=src["seed"], config=env.specification(), steps=count,
                      action_sha256=core.hash_array(used), metrics=env.report(),
                      observation_chain=core.fingerprint(tuple(obs_hashes)))
    finally:
        env.close()

    with output.open("xb") as f:
        np.savez_compressed(f, actions=used, rewards=np.array(rewards),
                            observations=np.array(obs_hashes), events="[]",
                            report=json.dumps(report, allow_nan=False))
    print(f"Checking all {count} steps again with the native exact audit.", flush=True)
    verified = replay(output)
    old = src["metrics"]
    new = report["metrics"]
    first = next((i for i, h in enumerate(obs_hashes) if h != old_obs[i]), None)
    comparison = dict(
        archived_steps=n, archived_strict=old["strict"],
        archived_action_sha256=src["action_sha256"],
        full_action_stream=report["action_sha256"] == src["action_sha256"],
        strict_agrees=old["strict"] == new["strict"],
        checks_agree=(old.get("detail") or {}).get("checks") == (new.get("detail") or {}).get("checks"),
        rewards_equal=np.array_equal(rewards, old_rewards),
        observations_bit_exact=first is None and count == n,
        first_different_observation=first,
        metrics_equal=new == old,
    )
    return report, rewards[-1], verified, comparison
