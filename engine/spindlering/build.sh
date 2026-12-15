#!/usr/bin/env bash
set -euo pipefail
mj=$(python -c 'import mujoco;print(mujoco.__path__[0])')
lib=("$mj"/libmujoco.so.*)
test 1 -eq ${#lib[@]}
dest=experiments/spindlering
mkdir -p "$dest"
tmp=$(mktemp "$dest/sense.XXXXXX.so")
gcc -O3 -Wall -Wextra -Werror -fPIC -shared -I"$mj/include" spindlering/sense.c -Wl,-rpath,"$mj" "${lib[0]}" -o "$tmp"
python -c 'import ctypes,sys;assert getattr(ctypes.CDLL(sys.argv[1]),"collect")' "$tmp"
mv "$tmp" "$dest/sense.so"
