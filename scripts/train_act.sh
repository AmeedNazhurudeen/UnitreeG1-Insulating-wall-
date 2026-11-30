#!/usr/bin/env bash
# Train ACT on our dataset. Usage: scripts/train_act.sh [--repo-id other/ds] [--key=value ...]
# Any --key=value overrides the matching default from configs/task.yaml (e.g. --steps=200).
source "$(dirname "$0")/common.sh"
require_env "$(cfg conda.train_env)"

REPO_ID="$(cfg dataset.hf_repo_id)"
if [[ "${1:-}" == "--repo-id" ]]; then REPO_ID="$2"; shift 2; fi
POLICY="${POLICY:-$(cfg train.policy)}"   # override: POLICY=diffusion scripts/train_act.sh
JOB="${POLICY}_$(cfg task.name)_$(date +%Y%m%d_%H%M)"
OUT="$(cfg paths.train_output)/$JOB"

DEFAULTS=(
  --dataset.repo_id="$REPO_ID"
  --policy.type="$POLICY" --policy.push_to_hub=false
  --steps="$(cfg train.steps)" --batch_size="$(cfg train.batch_size)"
  --save_freq="$(cfg train.save_freq)" --log_freq="$(cfg train.log_freq)"
  --wandb.enable="$(cfg train.wandb)"
  --output_dir="$OUT" --job_name="$JOB"
)
mapfile -t FLAGS < <(merge_flags DEFAULTS "$@")
OUT_FINAL="$(printf '%s\n' "${FLAGS[@]}" | sed -n 's/^--output_dir=//p')"

cd "$(cfg paths.unitree_lerobot)/unitree_lerobot/lerobot"
run python src/lerobot/scripts/lerobot_train.py "${FLAGS[@]}"
echo "Checkpoints: $OUT_FINAL/checkpoints/"
