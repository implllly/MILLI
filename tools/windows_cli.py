"""Native Windows entry point. Launch the same task code as the POSIX CLI."""

from pathlib import Path
import os
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
RUNNER = ROOT / "runner/milli.py"
PY = [sys.executable, "-B"]


def run(*args, **kw):
    return subprocess.run([*PY, *args], **kw).returncode


def smoke():
    with tempfile.TemporaryDirectory(prefix="milli-smoke-") as tmp:
        case = Path(tmp) / "case"
        print("Testing two RJ45 hold actions and HDF5 capture", flush=True)
        with (Path(tmp) / "run.json").open("wb") as log:
            result = run(RUNNER, "run", "base/01-ac-n00", case, "--agent", "hold",
                         "--frames", "2", "--record", stdout=log)
        if result:
            print((Path(tmp) / "run.json").read_text(errors="replace")[-1500:], file=sys.stderr)
            return result
        for op in ("audit", "record-info"):
            result = run(RUNNER, op, case)
            if result:
                return result
        print("Physics and capture OK. A hold command is expected to fail the assembly criterion.")
        return 0


def main(args):
    op = args[0] if args else "-h"
    if op in ("--help", "-h"):
        print(r"""MILLI | Native Windows x64
  .\milli.cmd smoke               Check physics, capture and replay
  .\milli.cmd eval --plan P --out DIR   Write evaluation.json, report.html and videos
  .\milli.cmd export --resume DIR       Repair missing media
  .\milli.cmd verify-export DIR         Verify the bundle
  .\milli.cmd collect --help      Plan, run and verify batch collection
  .\milli.cmd life --help        Everyday workcells, mounted views and replay
  .\milli.cmd cameras KEY         Inspect RGB sensors and available action chains
  .\milli.cmd run KEY DIR --agent POLICY  Fixed layout, optional --hand auto|left|right
  .\milli.cmd test N DIR --agent POLICY   New layout, or use --seed to reproduce one
  .\milli.cmd audit DIR           Replay a random or registered episode
  .\milli.cmd demo runs\first     Run and audit native reference actions (--number 1..33)
  .\milli.cmd render runs\usb     Export onboard RGB (optional --key KEY)
  .\milli.cmd frames DIR          Export images recorded in observations.h5
  .\milli.cmd check-tasks         Check reset, step and verdict across all tasks
  .\milli.cmd material run ...    Optional AC-One USB finish
  .\milli.cmd score catalog --unified   Inspect all 63 tasks and capabilities
  .\milli.cmd score plan unified DIR    Freeze a cross-domain evaluation plan
  .\milli.cmd score --help        Plans and scoring
  .\milli.cmd python FILE         Project Python environment
""", flush=True)
        return run(RUNNER, "--help")
    if op in {"eval", "export", "verify-export"}:
        return run("-m", "milli_eval.cli", *args)
    if op == "collect":
        return run("-m", "milli_collect.cli", *args[1:])
    from milli_eval.route import episode_path
    if op in {"audit", "record-info", "frames"} and len(args) > 1:
        args[1] = str(episode_path(args[1]))
    if op == "life" and len(args) > 2 and args[1] in {"audit", "replay"}:
        args[2] = str(episode_path(args[2]))
    if op == "life":
        return run(ROOT / "tools/life.py", *args[1:])
    if (op == "audit" and len(args) > 1 and (Path(args[1]) / "trace.npz").is_file()
            and (Path(args[1]) / "layout.json").is_file()):
        return run(ROOT / "tools/life.py", *args)
    if op == "test" or (
        op == "audit" and len(args) > 1 and (Path(args[1]) / "layout.json").is_file()
    ):
        return run(ROOT / "tools/random_eval.py", *args)
    if op == "smoke":
        return smoke()
    if op in ("demo", "render", "frames", "check-tasks"):
        return run(ROOT / "tools/quickstart.py", *args)
    if op == "score":
        return run(ROOT / "scorecard/score.py", *args[1:])
    if op == "material":
        return run(ROOT / "profiles/ac_usb.py", ROOT / "runner", *args[1:])
    if op == "python":
        return run(*args[1:])
    return run(RUNNER, *args)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
