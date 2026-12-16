"""Small runnable demos, public camera export and bounded installation tests."""
import argparse
from hashlib import sha256
import tempfile
import json
import platform
from pathlib import Path
import subprocess
import sys

from milli_sim import RGB_PYTHON, ROOT, session


def run_cli(*args):
    from engine.visual_profile import stamp
    entry = "tools/registered_visual.py" if stamp() else "runner/milli.py"
    subprocess.run([sys.executable, str(ROOT / entry), *map(str, args)], check=True)


def frames(directory):
    import h5py
    from PIL import Image
    from capture import check_file
    summary = check_file(directory)
    if not summary["image_sets"]:
        raise ValueError("No camera data. Use --observation rgb_proprio and --record.")
    output = directory / "frames"
    output.mkdir(exist_ok=False)
    with h5py.File(directory / "observations.h5", "r") as f:
        ticks = f["data/image_tick"]
        for name, data in f["data/images"].items():
            if not name.isidentifier():
                raise ValueError("Unexpected camera label")
            for i, tick in enumerate(ticks):
                dest = output / f"{name}-{int(tick):06d}.png"
                Image.fromarray(data[i]).save(dest)
    print("Exported", summary["image_sets"], "exposures per camera to", output)


def render(args):
    if not RGB_PYTHON.is_file():
        raise SystemExit("Run install.cmd on Windows or bash install.sh on Linux/macOS without --physics-only.")
    run_cli("run", args.key, args.directory, "--hand", args.hand, "--agent", "hold", "--frames", 1,
            "--observation", "rgb_proprio", "--samples", args.samples,
            "--width", args.width, "--record", "--language", "en")
    frames(args.directory)


def smoke():
    with session() as wc:
        from precisionbench.catalog import hold
        rows = {}
        for case in wc.schedule(track="base").values():
            rows.setdefault(case.task, case)
        assert len(rows) == 33
        selected = list(rows.values())
        for arm in ("piper", "l5", "panda"):
            selected.append(next(t for t in wc.schedule(arm=arm).values() if t.track == "usb"))
        selected.append(next(t for t in wc.schedule().values() if t.track == "icsp"))
        errors = []
        for n, case in enumerate(selected, 1):
            print(f"[{n}/{len(selected)}] {case.key}  {case.task}", flush=True)
            env = None
            try:
                env = case.open(observation="proprio", command="joint", horizon=1)
                obs, _ = env.reset(seed=case.seed)
                _, _, done, timeout, _ = env.step(hold(obs))
                if not (done or timeout) or type(env.report()["strict"]) is not bool:
                    raise RuntimeError("Missing terminal verdict")
            except Exception as exc:
                import traceback
                traceback.print_exc()
                errors.append((case.key, str(exc)))
            finally:
                if env is not None:
                    env.close()
        if errors:
            raise RuntimeError(errors)
        print("All tasks passed reset, one step and verdict checks. No assembly result inferred.")


def demo(args):
    import numpy as np
    from runner import milli
    key = f"{args.number:02}"
    data = ROOT / "runner/examples"
    item = json.loads((data / "examples.json").read_text())[key]
    tape = data / item["archive"]
    original = args.number == 5
    output = args.directory.resolve()
    if output.exists():
        raise FileExistsError("Choose an unused demo directory: " + str(output))
    pins = json.loads((ROOT / "runner/inventory.json").read_bytes())
    for path in (data / "examples.json", tape):
        entry = path.relative_to(ROOT / "runner").as_posix()
        if sha256(path.read_bytes()).hexdigest() != pins[entry]:
            raise ValueError("Reference file changed: " + entry)
    with np.load(tape, allow_pickle=False) as f:
        report = json.loads(str(f["report"]))
        reward = f["rewards"][-1]
    mode = args.mode
    if mode == "auto":
        mode = "archive" if sys.platform == "linux" and platform.machine() == "x86_64" else "native"
    print(f"Replaying {report['steps']} commands for {item['task']} ({mode}).", flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent, prefix="milli-demo-") as folder:
        local = Path(folder) / "episode.npz"
        with session(legacy_instruction=original):
            import precisionbench as pb
            if mode == "native":
                from native_reference import execute
                report, reward, verified, comparison = execute(tape, local)
            else:
                verified = pb.replay(tape)
        result = dict(reference=key, task=item["task"], seed=report["seed"], mode=mode,
                      replay=verified, **milli.result(report, reward))
        if mode == "native":
            result["compared_to_archive"] = comparison
        output.mkdir(exist_ok=False)
        if mode == "native":
            local.replace(output / local.name)
        (output / "verdict.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    print("Historical fixed-action replay. Excluded from policy scores.")


def main():
    p = argparse.ArgumentParser()
    actions = p.add_subparsers(dest="command", required=True)
    d = actions.add_parser("demo", help="replay an archived AC-One action sequence")
    d.add_argument("directory", type=Path)
    d.add_argument("--number", type=int, choices=range(1,34), default=31)
    d.add_argument("--mode", choices=("auto", "archive", "native"), default="auto",
                   help="archive audits every bit of the Linux record; native runs the commands, "
                        "audits a fresh trace and compares to the archive. Auto uses native on macOS, Linux ARM64 and Windows.")
    d.set_defaults(func=demo)
    r = actions.add_parser("render", help="run a one-action camera probe and export RGB PNGs")
    r.add_argument("directory", type=Path)
    r.add_argument("--key", default="base/02-ac-n00")
    r.add_argument("--hand", default="auto", choices=("auto", "left", "right"))
    r.add_argument("--samples", default=4, type=int)
    r.add_argument("--width", type=int, default=320)
    r.set_defaults(func=render)
    e = actions.add_parser("frames", help="export recorded exposures from a rollout")
    e.add_argument("directory", type=Path)
    e.set_defaults(func=lambda a: frames(a.directory))
    actions.add_parser("check-tasks").set_defaults(func=lambda a: smoke())
    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
