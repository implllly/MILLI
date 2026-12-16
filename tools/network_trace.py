"""Reintegrate the shipped RJ45 example once, verifying each observation before export."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from milli_sim import ROOT, session


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    path = parser.parse_args().output.resolve()
    tape = ROOT / "runner/examples/episodes/01-ac.npz"
    pins = json.loads((ROOT/"runner/inventory.json").read_bytes())
    if hashlib.sha256(tape.read_bytes()).hexdigest() != pins["examples/episodes/01-ac.npz"]:
        raise ValueError("Reference tape does not match runner/inventory.json")
    with np.load(tape, allow_pickle=False) as z:
        report = json.loads(str(z["report"]))
        actions, expected, rewards = z["actions"], z["observations"], z["rewards"]
    config = report["config"]
    with session():
        from precisionbench.core import make, fingerprint, ProtocolSpec
        spec = ProtocolSpec(**dict(config["protocol"], cameras=()))
        env = make(config["task"], spec, **config["options"])
        try:
            initial, _ = env.reset(seed=report["seed"])
            if fingerprint(initial) != expected[0]:
                raise ValueError("Initial state differs")
            states = [env.s.d.qpos.copy()]
            for i, action in enumerate(actions):
                obs, reward, done, timeout, _ = env.step(action)
                if (fingerprint(obs) != expected[i+1] or reward != rewards[i]
                        or (done or timeout) != (i == len(actions)-1)):
                    raise ValueError(f"Replay diverged at action {i}")
                states.append(env.s.d.qpos.copy())
            if env.report() != report["metrics"]:
                raise ValueError("Final metrics differ")
            with path.open("xb") as stream:
                np.savez_compressed(stream, qpos=states, hz=spec.hz, config=json.dumps(config),
                                    seed=report["seed"], action_sha256=report["action_sha256"])
            print(json.dumps(dict(verified_steps=len(actions), metrics=env.report())))
        finally:
            env.close()


if __name__ == "__main__":
    main()
