"""Command line for MILLI batch collection plans, execution and verification."""
import argparse
import json
from pathlib import Path
import sys

from .plan import plan_dataset
from .runner import run_dataset
from .verify import verify_dataset


def _print(value):
    print(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False))


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="milli collect",
        description="Plan, execute and verify resumable random-layout data collection.",
    )
    commands = parser.add_subparsers(dest="command", required=True)

    plan = commands.add_parser(
        "plan", help="freeze a collection config into a new dataset directory",
    )
    plan.add_argument("--config", type=Path, required=True,
                      help="JSON collection configuration")
    plan.add_argument("--dataset", type=Path, required=True,
                      help="new dataset directory")

    run = commands.add_parser(
        "run", help="execute planned episodes, one worker process per episode",
    )
    run.add_argument("--dataset", type=Path, required=True,
                     help="dataset directory created by collect plan")
    run.add_argument("--workers", type=int, default=1, metavar="N",
                     help="parallel episode worker processes, 1-64 (default 1)")
    run.add_argument("--resume", action="store_true",
                     help="validate completed episodes and continue pending work")
    run.add_argument("--retry-failed", action="store_true",
                     help="with --resume, retry error/interrupted episodes using their frozen seed")
    run.add_argument("--fail-fast", action="store_true",
                     help="stop starting new episodes after the first non-completed outcome")

    verify = commands.add_parser(
        "verify", help="verify layout, metadata, seeds, hashes and complete recordings",
    )
    verify.add_argument("dataset", type=Path)
    verify.add_argument("--allow-incomplete", action="store_true",
                        help="allow planned episodes that have not run yet")

    args = parser.parse_args(argv)
    try:
        if args.command == "plan":
            _, summary = plan_dataset(args.config, args.dataset)
            _print(summary)
            return 0
        if args.command == "run":
            summary = run_dataset(
                args.dataset,
                workers=args.workers,
                resume=args.resume,
                retry_failed=args.retry_failed,
                fail_fast=args.fail_fast,
            )
            processed = summary.pop("processed")
            summary["processed_count"] = len(processed)
            _print(summary)
            if args.fail_fast and summary["failures"]:
                return 1
            if summary["counts"]["pending"]:
                return 2
            return 0
        summary = verify_dataset(args.dataset, allow_incomplete=args.allow_incomplete)
        summary.pop("episodes", None)
        _print(summary)
        return 0
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
