#!/usr/bin/env bash
# Run with the LeRobot environment active. No Hub uploads.
set -euo pipefail
data=$(cd "${1:?supply the v3 dataset directory}" && pwd)
out=${2:?supply a new output directory}
python -m lerobot.scripts.lerobot_train \
  --dataset.repo_id=milli/acone_rj45 --dataset.root="$data" --dataset.video_backend=pyav \
  --policy.type=act --policy.device=cuda --policy.chunk_size=30 --policy.n_action_steps=30 \
  --policy.push_to_hub=false --output_dir="$out" --steps=300 --log_freq=10 --save_freq=100 \
  --eval_freq=0 --batch_size=8 --num_workers=6 --wandb.enable=false --seed=42
