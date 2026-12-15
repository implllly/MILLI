#!/usr/bin/env bash
# Build separate passive probes for the isolated connector and for a full manipulation trajectory.
set -euo pipefail
mj=$(python -c 'import mujoco;print(mujoco.__path__[0])')
out=experiments/usbbay
mkdir -p "$out"
library=("$mj"/libmujoco.so.*)
test 1 -eq "${#library[@]}"
for item in "meter meter stroke" "contact_log log measure" "witness witness witness" "witness formed formed_witness"; do
 read -r source name func <<< "$item"
 p=$(mktemp "$out/$name.XXXXXX.so")
 flags=()
 if [[ "$name" = "formed" ]];then flags+=(-DFORMED);fi
 gcc "${flags[@]}" -O3 -Wall -Wextra -fPIC -shared -I"$mj/include" usbbay/"$source.c" -Wl,-rpath,"$mj" "${library[0]}" -o "$p"
 python -c 'import ctypes,sys;assert getattr(ctypes.CDLL(sys.argv[1]),sys.argv[2])' "$p" "$func"
 if [ -e "$out/$name.so" ] && [ "${1-}" != "--replace" ]; then
    echo "Kept existing $name.so. Pass --replace to update a build."
    rm -f "$p"
 else
    mv "$p" "$out/$name.so"
 fi
done
