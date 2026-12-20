#!/usr/bin/env bash
set -euo pipefail
export CUDA_VISIBLE_DEVICES="" OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
case "$(uname -s)/$(uname -m)" in
  Darwin/arm64|Darwin/x86_64|Linux/aarch64|Linux/arm64)
    exec python build_posix.py ;;
  Linux/x86_64) ;;
  *) echo "Unsupported CPU build for $(uname -s)/$(uname -m)." >&2; exit 2 ;;
esac
mkdir -p experiments/{rj45,tht,pistongland} results/native
bash precisionbench/build_meter.sh
bash usbbay/build.sh
bash throughhole/build.sh
bash fastener/build.sh measure
for site in flexlock edgekey railmount springwire spindlering; do
  bash "$site/build.sh"
  bash metrology/build.sh "$site"
done
python -m pistongland.compile_curved
bash pistongland/build.sh test_rod
bash opticalseat/build_flex.sh
bash wirepath/build.sh monitor
bash microstage/build.sh monitor
bash datumplate/build.sh monitor

bash workpose/build.sh
python -m openports.build
python -m precisionheader.build
# Stage the observer so rebuilding cannot truncate a loaded shared object.
mesh_lib=$(mktemp results/native/.mesh_audit.XXXXXXXX)
trap 'rm -f "$mesh_lib"' EXIT
"${CXX:-c++}" -std=c++17 -O3 -fPIC -shared -Wall -Wextra \
  milli_living/mesh_audit.cpp -o "$mesh_lib"
mv "$mesh_lib" results/native/mesh_audit.so
