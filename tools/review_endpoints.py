"""Photograph successful and incomplete actions from one fixed contact view.

    milli python tools/review_endpoints.py runs/examples out --tasks laptop-usbc ear-tip

Reads the reference traces produced by check_domestic_actions.py. These cameras
have access to the ground truth. They cannot be used as policy observations.
"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image

import milli_sim


def viewpoint(d, name):
    """Reference framing in mm, fixed relative to the complete run at rest."""
    from milli_living.replay import review_pose

    def R(key):
        return d.body(key).xmat.reshape(3, 3)

    def p(key, delta=(0.0, 0.0, 0.0)):
        return 1000.0 * d.body(key).xpos + R(key) @ delta

    def pose(target, offset, lens=61.0, stop=48.0):
        cam = review_pose(0.001 * (target + offset), 0.001 * target, lens)
        cam["fstop"] = stop
        return cam

    if name in ("laptop-power", "laptop-usbc"):
        return pose(p("notebook", (-4, 0, 0)), R("notebook") @ [-17, -61, 10], 72, 64)
    if name == "ear-tip":
        return pose(p("earpiece", (0, -3, 17)), R("earpiece") @ [-55, -27, 11], 67, 64)
    if name == "zip-bag":
        # The documented skip control misses the seventh tooth from this end.
        return pose(p("seam/6"), R("pouch") @ [-18, 71, 11], 70, 71)
    if name == "bottle":
        return pose(p("bottle", (0, 0, -6)), [-112, 38, 4], 67, 51)
    if name == "keycap":
        return pose(p("switch", (0, 0, 5)), R("keyboard") @ [26, -102, 82], 72, 40)
    if name == "shirt-button":
        return pose(p("button", (0, 0, 1)), R("band") @ [1, -54, 29], 62, 67)
    if name == "remote":
        return pose(p("pack", (0, 0, 8)), R("pack") @ [17, -103, 112], 58, 32)
    if name == "refill":
        return pose(p("barrel", (46, 0, 0)), R("barrel") @ [21, -72, 17], 61, 57)
    if name == "change-refill":
        return pose(p("barrel") + [1, -40, 0], [-112, -108, 371], 49, 25)
    if name == "door-key":
        return pose(p("carcase", (115, 26, 124)), R("carcase") @ [332, 118, 84], 54, 26)
    if name == "lockbox":
        return pose(p("box", (0, 16, 53)), R("box") @ [177, 199, 65], 51, 28)
    if name == "yellow-leaf":
        return pose(p("leaf0/blade") + [34, 3, -8], [-173, -316, 154], 51, 28)
    raise ValueError(name)


def photograph(src, dest, name, verdicts, width, samples, threads):
    import mujoco as mj
    from milli_living.replay import play, read_trace

    directory = dest / name
    directory.mkdir(parents=True, exist_ok=False)
    first = src / name / "success" / "trace.npz"
    with play(first, "review", width, samples, threads) as player:
        trace = player.trace
        if str(trace["task"]) != "life/" + name:
            raise ValueError("example name does not match its trace")
        d = player.data
        d.qpos[:] = trace["qpos"][-1]
        mj.mj_forward(player.m, d)
        camera = viewpoint(d, name)
        checks = []
        for row in verdicts:
            fault = row["fault"]
            kind = fault or "success"
            path = src / name / kind
            result = json.loads((path / "result.json").read_text(encoding="utf8"))
            report = json.loads((path / "report.json").read_text(encoding="utf8"))
            file = path / "trace.npz"
            sha = hashlib.sha256(file.read_bytes()).hexdigest()
            other = read_trace(file)
            if (
                sha != result["trace_sha"]
                or result["layout_sha"] != verdicts[0]["layout_sha"]
                or result["example_fault"] != fault or result["fault"]
                or row["action_sha256"] != report["action_sha256"]
                or report["metrics"]["success"] != (not fault)
                or not row["physics"]
                or not row["regenerated_observations"]
                or any(
                    str(other[k]) != str(trace[k])
                    for k in ("model_sha", "robot", "seed", "task", "hz")
                )
                or not np.array_equal(other["qpos"][0], trace["qpos"][0])
            ):
                raise ValueError(f"mismatched run {path}")
            d.qpos[:] = other["qpos"][-1]
            d.time = float(other["time"][-1])
            mj.mj_forward(player.m, d)
            file_name = kind + ".png"
            Image.fromarray(player.renderer.frame(d, camera)).save(directory / file_name)
            checks.append(
                dict(file=file_name, trace_sha=sha, time=d.time, fault=fault, passed=not fault)
            )
            print(name, kind, round(d.time, 3), flush=True)
        meta = dict(
            task=name,
            seed=int(trace["seed"]),
            arm=str(trace["robot"]),
            camera=camera,
            width=width,
            samples=samples,
            offline=True,
            frames=checks,
        )
        (directory / "capture.json").write_text(
            json.dumps(meta, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf8"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("examples", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--tasks", nargs="+", help="Subset of audited scene names")
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--samples", type=int, default=20)
    parser.add_argument("--threads", type=int, default=6)
    args = parser.parse_args()
    src = args.examples.resolve(strict=True)
    dest = args.output.resolve()
    runs = json.loads((src / "actions.json").read_text(encoding="utf8"))["cases"]
    with milli_sim.session():
        from milli_living.expansion import catalog

        tasks = catalog()["tasks"]
        selected = [n.removeprefix("life/") for n in (args.tasks or tasks)]
        if len(selected) != len(set(selected)):
            parser.error("provide distinct task names")
        batches = {}
        for name in selected:
            key = "life/" + name
            if key not in tasks or (dest / name).exists():
                parser.error(f"choose a known task and fresh output for {key}")
            subset = {r["fault"]: r for r in runs if r["case"]["key"] == key}
            batches[name] = [subset[k] for k in ("", *tasks[key]["faults"])]
        for name, rows in batches.items():
            photograph(src, dest, name, rows, args.width, args.samples, args.threads)


if __name__ == "__main__":
    main()
