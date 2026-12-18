"""Replay household engineering examples and their negative controls.

Run through milli python tools/check_domestic_actions.py OUTPUT.
Use a fresh output directory, or pass --audit-only to check its contents again.
No engineering example is a policy result.
"""

import argparse
import io
import json
import sys
from contextlib import redirect_stdout
from pathlib import Path

import life

from runner.milli import load, require


def run_example(directory, task, spec, fault, audit_only):
    """Generate joint commands via the same CLI the examples document."""
    arm = spec["example_arms"][0]
    seed = spec["example_seed"]
    output = directory / task.split("/")[-1] / (fault or "success")
    if not audit_only:
        command = ["demo", task, str(output)]
        if fault:
            command.extend(["--fault", fault])
        with redirect_stdout(io.StringIO()):
            life.main(command)
    saved = load(output / "result.json")
    require(
        saved["privileged"]
        and saved["method"] == "privileged-reference"
        and saved["options"]["observation"] == "proprio"
        and saved["options"]["command"] == "joint"
        and saved["options"]["hz"] == 50,
        "wrong demonstration protocol",
    )
    require(
        saved["seed"] == seed
        and saved["case"] == dict(key=task, arm=arm)
        and saved["example_fault"] == fault and not saved["fault"],
        "unexpected demo configuration",
    )
    audit = life.audit(argparse.Namespace(directory=output, with_images=False))
    require(audit["physics"] and audit["regenerated_observations"], "missing resimulation")
    require(audit["success"] == (not fault), f"wrong verdict: {task} {arm} {seed} {fault}")
    report = load(output / "report.json")
    return dict(
        **audit,
        fault=fault,
        layout_sha=saved["layout_sha"],
        action_sha256=report["action_sha256"],
        metrics=report["metrics"],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--tasks", nargs="+", help="Only these tasks, with or without life/ prefix")
    parser.add_argument(
        "--audit-only", action="store_true", help="Check existing runs without writing"
    )
    args = parser.parse_args()
    directory = args.directory.resolve()
    catalog = life.prototypes(argparse.Namespace(seed=None))["tasks"]
    tasks = [life.key(x) for x in args.tasks] if args.tasks else list(catalog)
    if len(set(tasks)) != len(tasks) or not set(tasks) <= set(catalog):
        parser.error(f"choose distinct tasks from {list(catalog)}")
    if not args.audit_only:
        directory.mkdir(parents=True, exist_ok=False)
    rows = []
    for task in tasks:
        spec = catalog[task]
        layout = None
        actions = set()
        for fault in ("", *spec["faults"]):
            print(task, fault or "success", file=sys.stderr, flush=True)
            row = run_example(directory, task, spec, fault, args.audit_only)
            if layout is None:
                layout = row["layout_sha"]
            require(layout == row["layout_sha"], f"control layout changed: {task}")
            require(row["action_sha256"] not in actions, f"duplicate actions: {task}")
            actions.add(row["action_sha256"])
            rows.append(row)
    summary = dict(
        tasks=len(tasks),
        positives=len(tasks),
        negatives=len(rows) - len(tasks),
        resimulated=len(rows),
        privileged=True,
    )
    if not args.audit_only:
        (directory / "actions.json").write_text(
            json.dumps(dict(**summary, cases=rows), indent=2, ensure_ascii=False, allow_nan=False)
            + "\n",
            encoding="utf-8",
        )
    print(json.dumps(summary))


if __name__ == "__main__":
    main()
