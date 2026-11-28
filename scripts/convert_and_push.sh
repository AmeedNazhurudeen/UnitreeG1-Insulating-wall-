#!/usr/bin/env bash
# Renumber recorded episodes and convert them to a LeRobot dataset (optionally push to HF).
# Usage: scripts/convert_and_push.sh [--no-push | --push] [--overwrite]
#        DATA_ROOT=... REPO_ID=... scripts/convert_and_push.sh   (other data; scripts/convert_and_push_sim.sh does this for sim data)
# NOTE: upstream convert_unitree_json_to_lerobot.py silently rm -rf's
#       ~/.cache/huggingface/lerobot/<repo_id> if it exists, so this wrapper refuses unless --overwrite.
source "$(dirname "$0")/common.sh"
require_env "$(cfg conda.train_env)"

PUSH="$(cfg dataset.push_to_hub)"; OVERWRITE=0
for a in "$@"; do
  case "$a" in
    --no-push) PUSH=false ;;
    --push) PUSH=true ;;
    --overwrite) OVERWRITE=1 ;;
    *) echo "unknown arg $a"; exit 1 ;;
  esac
done

DATA_ROOT="${DATA_ROOT:-$(cfg paths.data_root)}"
TASK_DIR="$DATA_ROOT/$(cfg task.name)"
REPO_ID="${REPO_ID:-$(cfg dataset.hf_repo_id)}"
ROBOT_TYPE="$(cfg robot.ee --map ee_map.robot_type)"
UL="$(cfg paths.unitree_lerobot)"
LOCAL_DS="${HF_LEROBOT_HOME:-$HOME/.cache/huggingface/lerobot}/$REPO_ID"

[[ -d "$TASK_DIR" ]] || { echo "No episodes at $TASK_DIR"; exit 1; }
# The converter ingests EVERY task folder under DATA_ROOT; make sure only ours is there.
OTHERS=$(find "$DATA_ROOT" -mindepth 1 -maxdepth 1 -type d ! -name "$(cfg task.name)")
[[ -z "$OTHERS" ]] || { echo "Other task folders in $DATA_ROOT would be merged in:"; echo "$OTHERS"; exit 1; }
if [[ -e "$LOCAL_DS" && $OVERWRITE == 0 ]]; then
  echo "$LOCAL_DS exists and the converter would delete it. Re-run with --overwrite if that's intended."; exit 1
fi

N=$(find "$TASK_DIR" -mindepth 1 -maxdepth 1 -type d | wc -l)
echo "Episodes: $N   robot_type: $ROBOT_TYPE   repo: $REPO_ID   push: $PUSH"

cd "$UL"
run python unitree_lerobot/utils/sort_and_rename_folders.py --data-dir "$TASK_DIR"
PUSH_FLAG=--no-push-to-hub; [[ "$PUSH" == true ]] && PUSH_FLAG=--push-to-hub
run python unitree_lerobot/utils/convert_unitree_json_to_lerobot.py \
  --raw-dir "$DATA_ROOT" --repo-id "$REPO_ID" --robot-type "$ROBOT_TYPE" $PUSH_FLAG
