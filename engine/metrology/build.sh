#!/usr/bin/env bash
set -eu
mj=$(python -c 'import mujoco;print(mujoco.__path__[0])')
lib=("$mj"/libmujoco.so.*)
test 1 -eq $# && test 1 -eq $(printf "%s\n" "$mj"/libmujoco.so.*|wc -l)
case "$1" in spindlering|springwire|railmount|flexlock|edgekey|throughhole|usbbay|fastener) ;; *) exit 2;; esac
dest="experiments/$1"
test -d "$dest"
tmp=$(mktemp "$dest/monitor.XXXXXX.so")
gcc -O3 -Wall -Wextra -Werror -fPIC -shared -I"$mj/include" "$1/monitor.c" -Wl,-rpath,"$mj" "$lib" -o "$tmp"
python -c 'import ctypes,sys;assert getattr(ctypes.CDLL(sys.argv[1]),"tracked")' "$tmp"
mv "$tmp" "$dest/monitor.so"
