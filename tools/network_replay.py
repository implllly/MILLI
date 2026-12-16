"""Offline, mounted-camera RJ45 movie from a verified network_trace.py export."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image

from engine.visual_profile import profile
from milli_sim import ROOT, session


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("movie", type=Path)
    parser.add_argument("--width", type=int, default=512)
    parser.add_argument("--samples", type=int, default=5)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--fps", type=int, default=12)
    parser.add_argument("--camera", choices=("head", "right_wrist"), default="right_wrist")
    args = parser.parse_args()
    target = args.movie.resolve()
    if target.exists() or target.suffix.lower() != ".mp4":
        parser.error("Choose an unused .mp4 path")
    if not (96 <= args.width <= 2048 and args.width % 16 == 0 and
            1 <= args.samples <= 512 and 1 <= args.threads <= 64 and 1 <= args.fps <= 50):
        parser.error("Invalid render budget")
    with np.load(args.trace, allow_pickle=False) as z:
        qpos, hz, config, seed, key = (z[k] for k in ("qpos", "hz", "config", "seed", "action_sha256"))
    with np.load(ROOT/"runner/examples/episodes/01-ac.npz", allow_pickle=False) as src:
        report = json.loads(str(src["report"]))
    spec = report["config"]
    if (str(key) != report["action_sha256"] or json.loads(str(config)) != spec
            or int(seed) != report["seed"] or int(hz) != spec["protocol"]["hz"]):
        raise ValueError("Incompatible reference")
    with session():
        from ethernet.export import Frame
        from milli_living.replay import movie
        from precisionbench.core import make, ProtocolSpec
        env = make(spec["task"], ProtocolSpec(**dict(spec["protocol"], cameras=())), **spec["options"])
        view = None
        try:
            env.reset(seed=int(seed))
            if (qpos.shape != (report["steps"]+1, env.a.m.nq) or not np.isfinite(qpos).all()
                    or not np.array_equal(env.s.d.qpos, qpos[0])):
                raise ValueError("Incompatible positions")
            view = Frame(env.a, args.width, args.samples, args.threads)
            n = round((len(qpos)-1)*args.fps/int(hz))
            ids = np.rint(np.linspace(0, len(qpos)-1, n+1)).astype(int)
            with TemporaryDirectory() as tmp, movie(target, args.width, args.fps) as append:
                path = Path(tmp)/"shot.png"
                for i, step in enumerate(ids):
                    view.capture(qpos[step], args.camera, path)
                    with Image.open(path) as im:
                        append(np.asarray(im.convert("RGB")))
                    if i % 10 == 0 or i == n:
                        print(profile(), args.camera, i+1, "/", n+1, flush=True)
        finally:
            if view is not None:
                view.close()
            env.close()


if __name__ == "__main__":
    main()
