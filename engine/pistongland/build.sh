#!/usr/bin/env bash
set -euo pipefail
mj=$(python -c 'import mujoco;print(mujoco.__path__[0])')
lib=("$mj"/libmujoco.so.*)
test 1 -eq ${#lib[@]}
dest=experiments/pistongland
mkdir -p "$dest"
for name in "$@"; do
 case "$name" in test_rod|material|measure) ;; *) exit 1 ;; esac
 tmp=$(mktemp "$dest/$name.XXXXXX.so")
 g++ -Wall -Wextra -Werror -O3 -std=c++17 -fPIC -shared -I"$mj/include" "pistongland/$name.cpp" -Wl,-rpath,"$mj" "${lib[0]}" -o "$tmp"
 python -c 'import ctypes,sys;ctypes.CDLL(sys.argv[1])' "$tmp"
 mv "$tmp" "$dest/$name.so"
done
