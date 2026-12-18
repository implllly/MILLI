#!/usr/bin/env bash
# Target of <workspace>/scripts/eval_policy.sh for XPolicyLab sim launches.
set -euo pipefail

# Resolve each link relative to its owner using the macOS and Linux readlink API.
entry=${BASH_SOURCE[0]}
while [[ -L "$entry" ]]; do
    directory="$(cd -P "$(dirname "$entry")" && pwd)"
    entry="$(readlink "$entry")"
    [[ "$entry" = /* ]] || entry="$directory/$entry"
done
root="$(cd -P "$(dirname "$entry")/../.." && pwd)"
if [[ "$OSTYPE" == linux* ]]; then
    export MUJOCO_GL="${MUJOCO_GL:-osmesa}"
fi
exec bash "$root/milli" python "$root/tools/xpl_client.py" "$@"
