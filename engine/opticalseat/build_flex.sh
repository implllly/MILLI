#!/usr/bin/env bash
set -eu
mj=$(python -c 'import mujoco;print(mujoco.__path__[0])')
lib=("$mj"/libmujoco.so.*)
test 1 -eq "${#lib[@]}"
dest=experiments/opticalseat
mkdir -p "$dest"
tmp=$(mktemp "$dest/spring.XXXXXX.so")
gcc -O3 -Wall -Wextra -Werror -fPIC -shared -I"$mj/include" opticalseat/flexmeter.c -Wl,-rpath,"$mj" "${lib[0]}" -lm -o "$tmp"
python -c 'import ctypes,sys;assert getattr(ctypes.CDLL(sys.argv[1]),"padstep")' "$tmp"
mv "$tmp" "$dest/spring.so"
sha256sum "$dest/spring.so"
