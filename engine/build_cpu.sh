#!/usr/bin/env bash
set -euo pipefail
export CUDA_VISIBLE_DEVICES="" OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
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
bash opticalseat/build_flex.sh
bash wirepath/build.sh monitor
bash microstage/build.sh monitor
bash datumplate/build.sh monitor

bash workpose/build.sh
python -m openports.build
python -m precisionheader.build
