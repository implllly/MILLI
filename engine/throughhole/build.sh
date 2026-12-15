#!/usr/bin/env bash
set -eu
mj=$(python -c 'import mujoco;print(mujoco.__path__[0])')
lib=("$mj"/libmujoco.so.*)
test 1 -eq "${#lib[@]}"
f=$(mktemp experiments/tht/obs.XXXXXX.so)
gcc -fPIC -Wall -Wextra -O3 -shared -I"$mj/include" throughhole/measure.c "${lib[0]}" -Wl,-rpath,"$mj" -o "$f"
python -c 'import sys,ctypes;assert ctypes.CDLL(sys.argv[1]).trace' "$f"
mv "$f" experiments/tht/observer.so
