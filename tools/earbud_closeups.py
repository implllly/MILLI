"""Reproduce the three review cameras used with the seed-4 AC-One earbud demo."""
import argparse
from pathlib import Path

import mujoco as mj
from PIL import Image

from engine.visual_profile import profile
from milli_sim import session


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--width", type=int, default=1024)
    parser.add_argument("--samples", type=int, default=36)
    args = parser.parse_args()
    src = args.trace.resolve()
    folder = args.output.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    with session():
        from milli_living.replay import play, review_pose
        with play(src, "review", args.width, args.samples, 3) as player:
            trace = player.trace
            if (str(trace["task"]) != "life/earbuds" or str(trace["robot"]) != "ac"
                    or int(trace["seed"]) != 4 or len(trace["qpos"]) != 911):
                raise ValueError("Expected the AC-One earbud demo, seed 4, 910 steps")
            d = player.data
            for i, style in ((724, "front"), (147, "tilt"), (608, "review")):
                d.qpos[:] = trace["qpos"][i]
                mj.mj_forward(player.m, d)
                if style == "front":
                    case = d.body("case")
                    target = case.xpos + [0., 0., .028]
                    eye = target + case.xmat.reshape(3, 3) @ [-.177, -.033, .063]
                    camera = review_pose(eye, target, 77.)
                elif style == "tilt":
                    target = d.body("bud_L").xpos + [0., 0., .012]
                    camera = review_pose(target + [-.106, -.078, .018], target, 86.)
                else:
                    camera = dict(player.fixed)
                camera["fstop"] = 20.
                image = player.renderer.frame(d, camera)
                with (folder / f"{profile()}-{i}-{style}.png").open("xb") as stream:
                    Image.fromarray(image).save(stream, format="PNG")


if __name__ == "__main__":
    main()
