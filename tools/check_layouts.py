"""Short contract checks, no reference actions or task-success screening.

bash milli python tools/check_layouts.py --seed 42 --paired
"""
import argparse
from contextlib import closing
import json

import numpy as np

import milli_sim


def probe(t, seed, posture, action):
    from precisionbench.catalog import hold
    from precisionbench.core import fingerprint

    with closing(t.open("proprio", action, posture=posture, horizon=1, hz=20)) as env:
        obs, info = env.reset(seed=seed)
        assert obs["time_s"].item() == 0.0
        assert not info and not set(obs).intersection(("placement", "seed", "layout", "posture"))
        assert env.observation_space.contains(obs)
        assert fingerprint(obs) == fingerprint(env.native._observe())
        d = env.native.a.d
        if t.start == "feed":
            assert d.time == 0 and not d.ncon and not getattr(env.native, "presteps", 0)
            assert np.array_equal(obs["q"], obs["target_q"])
            assert np.allclose(obs["gripper"], obs["target_gripper"], rtol=0, atol=1e-9)
        else:
            from fastener.sensing import state
            from fastener.baseline import archive
            x, _, _ = archive(env.manifest["placement"]["checkpoint"], env.native.mode)
            assert np.array_equal(state(d), x), "loaded key state changed"
        start = obs["q"].copy()
        first = d.qpos.copy()
        command = hold(obs, action)
        if action == "joint" and t.start == "feed":
            command[0] += .00005
        assert env.action_space.contains(command)
        after, reward, term, cut, _ = env.step(command)
        assert (term or cut) and np.isfinite(reward)
        assert after["time_s"].item() > 0 and env.observation_space.contains(after)
        if action == "joint" and t.start == "feed":
            assert abs(after["target_q"][0] - command[0]) < 1e-10
        assert isinstance(env.report()["strict"], bool)
        return env.manifest, start, first, len(command)


def check(case, seed, paired, action):
    draw, q, positions, size = probe(case, seed, None, action)
    assert draw["posture"] == ("handoff" if case.start == "handoff" else "home")
    if paired and case.start == "feed":
        other, r, check_pos, _ = probe(case, seed, "ready", action)
        assert dict(draw, posture="ready") == other
        assert not np.array_equal(q, r)
        offset = 16 if case.arm == "ac" and case.station not in (1, 4) else len(q) + 2
        assert np.array_equal(positions[offset:], check_pos[offset:])
    print(json.dumps(dict(number=case.number, arm=case.arm, action=action, size=size,
                          paired=bool(paired and case.start == "feed"), layout=draw)),
          flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--arm", choices=("ac", "l5", "piper", "panda"))
    parser.add_argument("--number", type=int, nargs="+", choices=range(1, 34))
    parser.add_argument("--paired", action="store_true")
    parser.add_argument("--action", default="joint",
                        choices=("joint", "pose_base", "delta_base", "delta_tool"))
    args = parser.parse_args()
    with milli_sim.session() as wc:
        from milli_layouts import task
        from precisionbench.catalog import BY_NAME

        pairs = {(t.task, t.arm) for t in wc.schedule().values()}
        assert len(pairs) == 45 and len(BY_NAME) == 33
        count = 0
        for number, name in enumerate(BY_NAME, 1):
            for arm in wc.ARMS:
                if (name, arm) not in pairs or (args.number and number not in args.number):
                    continue
                if args.arm is not None and arm != args.arm:
                    continue
                check(task(number, arm), args.seed, args.paired, args.action)
                count += 1
        if not count:
            raise ValueError("no such task and robot pair")


if __name__ == "__main__":
    main()
