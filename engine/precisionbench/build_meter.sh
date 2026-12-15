#!/usr/bin/env bash
# Call from the project root with the intended MuJoCo wheel on PATH.
set -euo pipefail
mj=$(python -c 'import mujoco;print(mujoco.__path__[0])')
out=experiments/rj45
mkdir -p "$out"
lib=("$mj"/libmujoco.so.*)
test 1 -eq "${#lib[@]}"
tmp=$(mktemp "$out/scope.XXXXXX.so")
trap 'rm -f "$tmp"' EXIT
gcc -O3 -Wall -fPIC -shared -I"$mj/include" ethernet/scope.c -Wl,-rpath,"$mj" "${lib[0]}" -o "$tmp"
python -c 'import ctypes,sys; assert ctypes.CDLL(sys.argv[1]).sweep' "$tmp"
if [ -e "$out/scope.so" ] && [ "${1-}" != '--replace' ]; then
  echo 'Validated a new build, retained existing scope.so. Pass --replace to install it.'
else
  mv "$tmp" "$out/scope.so"
fi
