"""MILLI-side worker for a 30 FPS Gymnasium environment."""
import sys

import numpy as np

from .ac_one import HZ, FPS, active_targets, check, encode
from .wire import output_pipe, receive, send


def tick_at(frame):
    return round(frame * HZ / FPS)


def main():
    out = output_pipe()
    import milli_sim

    length, stride, threads, samples = map(int, sys.argv[1:])
    with milli_sim.environment(1, arm="ac", observation="rgb_proprio", command="joint",
                               hz=HZ, language="en", posture="ready", width=640,
                               samples=samples, stride=stride, render_threads=threads,
                               horizon=tick_at(length)) as (_, env):
        from ac_compare.front import PARK
        done = True
        while True:
            try:
                req = receive(sys.stdin.buffer)
            except EOFError:
                break
            if "seed" in req:
                seed = int(req["seed"])
                obs, _ = env.reset(seed=None if seed < 0 else seed)
                port = env.interface()
                check(port)
                frame, done = 0, False
                send(out, **encode(obs, port.control_hand, PARK), task=obs["instruction"])
                continue
            if done:
                raise RuntimeError("reset required")
            goal, = active_targets(req["action"][None], port)
            clipped = np.clip(goal, port.low, port.high)
            count = tick_at(frame + 1) - tick_at(frame)
            frame += 1
            start = np.r_[obs["target_q"], obs["target_gripper"]]
            for target in np.linspace(start, clipped, count + 1)[1:]:
                obs, _, term, trunc, _ = env.step(target)
                done = term or trunc
                if done:
                    break
            success = bool(env.report()["strict"]) if done else False
            send(out, **encode(obs, port.control_hand, PARK), terminated=term,
                 truncated=trunc, success=success, clipped=np.count_nonzero(goal != clipped))


if __name__ == "__main__":
    main()
