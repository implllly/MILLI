"""Generate matched, native onboard views. Run with bash milli python tools/visual_survey.py."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np
from PIL import Image

import milli_sim
from engine.visual_profile import PROFILES, stamp

STATIONS = "01 02 03 04 09 10 11 12 13 15 18 21 23 26 30".split()
EVERYDAY = "earbuds zipper lens binder stapler lint-filter".split()


def reset_view(name, profile, args, folder):
    key = f"base/{name}-ac-n00" if name in STATIONS else "life/" + name
    os.environ["MILLI_VISUAL_PROFILE"] = profile
    start = time.monotonic()
    with milli_sim.environment(key, observation="rgb_proprio", command="joint",
                               width=args.width, samples=args.samples, render_threads=args.threads,
                               horizon=1, hz=20) as (case, env):
        seed = case.seed if name in STATIONS else args.seed
        obs, _ = env.reset(seed=seed)
        elapsed = time.monotonic() - start
    state = hashlib.sha256()
    for field in sorted(obs.keys() - {"images"}):
        value = np.asarray(obs[field])
        if value.dtype.hasobject:
            raise ValueError(field)
        state.update(field.encode() + str(value.shape).encode() + value.tobytes())
    dest = folder / name / profile
    dest.mkdir(parents=True, exist_ok=False)
    cameras = {}
    for camera, rgb in obs["images"].items():
        if not camera.isidentifier() or rgb.dtype != np.uint8 or rgb.shape != (args.width*3//4, args.width, 3):
            raise ValueError(f"Unexpected AC-One view {camera}: {rgb.shape}")
        path = dest / (camera + ".png")
        Image.fromarray(rgb).save(path)
        cameras[camera] = hashlib.sha256(path.read_bytes()).hexdigest()
    if not cameras:
        raise ValueError("No mounted cameras")
    record = dict(key=key, seed=int(seed), profile=profile, visual_revision=stamp() or "legacy",
                  width=args.width, samples=args.samples,
                  threads=args.threads, seconds_to_first_observation=round(elapsed, 3),
                  state_sha256=state.hexdigest(), cameras=cameras)
    (dest / "metadata.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    print(name, profile, " ".join(cameras), f"{elapsed:.2f}s", flush=True)
    return record


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--cells", nargs="+", choices=STATIONS+EVERYDAY, default=STATIONS+EVERYDAY)
    p.add_argument("--profiles", nargs="+", choices=PROFILES, default=["legacy", "realistic"])
    p.add_argument("--width", type=int, default=480)
    p.add_argument("--samples", type=int, default=6)
    p.add_argument("--threads", type=int, default=3)
    p.add_argument("--seed", type=int, default=4, help="Everyday seed. Industrial cases use their registered seed.")
    args = p.parse_args()
    for name in args.cells:
        rows = [reset_view(name, profile, args, args.out.resolve()) for profile in args.profiles]
        if any(row["state_sha256"] != rows[0]["state_sha256"] or
               row["cameras"].keys() != rows[0]["cameras"].keys() for row in rows[1:]):
            raise RuntimeError(f"{name} reset state or camera inventory changed")


if __name__ == "__main__":
    main()
