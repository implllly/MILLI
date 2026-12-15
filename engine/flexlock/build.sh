#!/usr/bin/env bash
set -euo pipefail
mj=$(python -c 'import mujoco;print(mujoco.__path__[0])')
lib=("$mj"/libmujoco.so.*)
test 1 -eq ${#lib[@]}
dest=experiments/flexlock
mkdir -p "$dest"
tmp=$(mktemp "$dest/watch.XXXXXX.so")
gcc -O3 -Wall -Wextra -Werror -fPIC -shared -I"$mj/include" flexlock/watch.c -Wl,-rpath,"$mj" "${lib[0]}" -o "$tmp"
python -c 'import ctypes,sys;assert getattr(ctypes.CDLL(sys.argv[1]),"witness")' "$tmp"
mv "$tmp" "$dest/watch.so"
