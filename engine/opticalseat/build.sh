#!/usr/bin/env bash
set -eu
mj=$(python -c 'import mujoco;print(mujoco.__path__[0])')
lib=("$mj"/libmujoco.so.*)
test 1 -eq "${#lib[@]}"
dest=experiments/opticalseat
mkdir -p "$dest"
tmp=$(mktemp "$dest/meter.XXXXXX.so")
gcc -O3 -Wall -Wextra -Werror -fPIC -shared -I"$mj/include" opticalseat/instrument.c -Wl,-rpath,"$mj" "${lib[0]}" -lm -o "$tmp"
python -c 'import ctypes,sys;assert getattr(ctypes.CDLL(sys.argv[1]),"evaluate")' "$tmp"
mv "$tmp" "$dest/meter.so"
sha256sum "$dest/meter.so"
