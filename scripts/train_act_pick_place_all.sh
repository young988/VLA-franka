#!/usr/bin/env bash
set -euo pipefail

LEROBOT_TRAIN="/home/young/miniconda3/envs/lerobot/bin/lerobot-train"
DATASET_ROOT="/home/young/VLA/dataset/franka/pick_place"
OUTPUT_ROOT="/home/young/VLA/outputs/train"
LOG_DIR="${OUTPUT_ROOT}/logs"

mkdir -p "${LOG_DIR}"

run_act_job() {
  local task_name="$1"
  local exclude_eps="$2"
  local out_dir="${OUTPUT_ROOT}/pick_place_${task_name}_act"
  local log_file="${LOG_DIR}/pick_place_${task_name}_act.log"

  echo "[$(date '+%F %T')] === Starting ACT training: pick_place_${task_name}_act ===" | tee -a "${LOG_DIR}/train_act_queue.log"

  local extra_args=()
  if [[ -n "${exclude_eps}" ]]; then
    extra_args+=(--dataset.exclude_episodes="${exclude_eps}")
  fi

  "${LEROBOT_TRAIN}" \
    --dataset.repo_id="local/franka_${task_name}" \
    --dataset.root="${DATASET_ROOT}/${task_name}" \
    "${extra_args[@]}" \
    --policy.type=act \
    --policy.push_to_hub=false \
    --accelerator.mixed_precision=bf16 \
    --output_dir="${out_dir}" \
    --job_name="pick_place_${task_name}_act" \
    --batch_size=8 \
    --num_workers=4 \
    --steps=30000 \
    --log_freq=200 \
    --save_checkpoint=true \
    --save_freq=10000 \
    2>&1 | tee "${log_file}"

  echo "[$(date '+%F %T')] === Finished ACT training: pick_place_${task_name}_act ===" | tee -a "${LOG_DIR}/train_act_queue.log"
}

# 1. plastic_bottle: 60/60 episodes valid (29,303 frames)
run_act_job "plastic_bottle" ""

# 2. red_chili_pepper: 26/30 episodes valid; exclude 4 motionless/empty episodes [22, 23, 24, 29]
run_act_job "red_chili_pepper" "[22,23,24,29]"

# 3. red_cube: 27/30 episodes valid; exclude 3 motionless/empty episodes [7, 8, 9]
run_act_job "red_cube" "[7,8,9]"

echo "[$(date '+%F %T')] === All 3 ACT training jobs completed ===" | tee -a "${LOG_DIR}/train_act_queue.log"
