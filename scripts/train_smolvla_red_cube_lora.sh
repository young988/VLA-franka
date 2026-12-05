#!/usr/bin/env bash
set -euo pipefail

/home/young/miniconda3/envs/lerobot/bin/lerobot-train \
  --dataset.repo_id=local/franka_red_cube \
  --dataset.root=/home/young/VLA/dataset/franka/pick_place/red_cube \
  --policy.path=lerobot/smolvla_base \
  --policy.empty_cameras=1 \
  --policy.use_amp=true \
  --policy.use_peft=true \
  --policy.push_to_hub=false \
  --peft.method_type=LORA \
  --peft.r=16 \
  --peft.lora_alpha=32 \
  --rename_map='{"observation.images.front": "observation.images.camera1", "observation.images.wrist": "observation.images.camera2"}' \
  --output_dir=/home/young/VLA/outputs/train/smolvla_red_cube_lora \
  --job_name=smolvla_red_cube_lora \
  --batch_size=8 \
  --num_workers=4 \
  --steps=5000 \
  --log_freq=50 \
  --save_checkpoint=true \
  --save_freq=1000
