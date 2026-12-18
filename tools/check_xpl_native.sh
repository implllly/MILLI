#!/usr/bin/env bash
# Smoke test through the unmodified XPolicyLab policy launcher and MILLI simulator.
set -euo pipefail
if [[ $# -ne 3 ]]; then
    echo "Usage: bash tools/check_xpl_native.sh POLICY_CONDA_ENV EVAL_CONDA_ENV NEW_OUTPUT_DIR" >&2
    exit 2
fi
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
work="$(dirname "$root")"
case "$3" in
    /*) out="$3" ;;
    *) out="$PWD/$3" ;;
esac
if [[ -e "$out" || -L "$out" ]]; then
    echo "Use a new output directory." >&2
    exit 1
fi
command -v conda >/dev/null || { echo "The upstream demo_policy launcher needs Conda." >&2; exit 1; }
bash "$root/milli" xpl setup --check
export EVAL_ENV_TYPE=sim MILLI_XPL_OUT="$out"
export MILLI_XPL_FRAMES=2 MILLI_XPL_SEEDS=20,21 MILLI_XPL_TASKS=lens,ffc
export MILLI_XPL_OBSERVATION=proprio MILLI_XPL_WIDTH=320 MILLI_XPL_THREADS=2
unset MILLI_XPL_PLAN MILLI_XPL_MANIFEST MILLI_XPL_DOMAIN
(
    cd "$work/XPolicyLab/policy/demo_policy"
    bash eval.sh MILLI lens demo milli_dual6 joint 0 0 0 "$1" "$2"
)
bash "$root/milli" xpl results --out "$out" > /dev/null
"$root/.venv/bin/python" - "$out" <<'PY'
from pathlib import Path
import json
import sys

out = Path(sys.argv[1])
summary = json.loads((out / "summary.json").read_bytes())
if not (summary["bench_name"] == "MILLI" and summary["policy_name"] == "demo_policy" and
        summary["verification"]["complete"] and summary["planned"] == summary["scored"] == 4 and
        summary["success_rate"] is None and (out / "episodes.csv").is_file() and
        (out / "eval/evaluation.json").is_file() and (out / "eval/report.html").is_file()):
    raise SystemExit("Unexpected result for the two-task diagnostic")
print("Verified four diagnostic episodes through XPolicyLab eval.sh")
PY
