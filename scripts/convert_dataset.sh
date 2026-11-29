#!/usr/bin/env bash
# Convert staged raw episodes into a LeRobot dataset (Unitree format, local only, no upload).
#
#   scripts/convert_dataset.sh <raw_dir> <repo_id> [--overwrite]
#
#   <raw_dir>  folder that CONTAINS task folders, each holding episode_XXXX folders
#              (make it with tools/select_episodes.py; never point this at the originals)
#   <repo_id>  local name, e.g. local/g1_insulation_push
#
# The upstream converter silently deletes an existing dataset of the same name, so this
# wrapper refuses unless you pass --overwrite.
source "$(dirname "${BASH_SOURCE[0]}")/_common.sh"

RAW_DIR="${1:?usage: $0 <raw_dir> <repo_id> [--overwrite]}"
REPO_ID="${2:?usage: $0 <raw_dir> <repo_id> [--overwrite]}"
[[ -d "$RAW_DIR" ]] || die "$RAW_DIR does not exist"
[[ "$(realpath "$RAW_DIR")" != "$(realpath "$G1_DATASET_ROOT")"* ]] || die "raw_dir must be a staged COPY, not the recordings"
[[ -e "$G1_LEROBOT_HOME/$REPO_ID" && "${3:-}" != "--overwrite" ]] \
  && die "$G1_LEROBOT_HOME/$REPO_ID exists and would be deleted; pass --overwrite if intended"

export PYTHONNOUSERSITE=1 HF_LEROBOT_HOME="$G1_LEROBOT_HOME" HF_HUB_OFFLINE=1
cd "$G1_LEROBOT_REPO"
"$G1_LEROBOT_PYTHON" unitree_lerobot/utils/convert_unitree_json_to_lerobot.py \
  --raw-dir "$RAW_DIR" --repo-id "$REPO_ID" --robot-type "$G1_LEROBOT_ROBOT_TYPE" --no-push-to-hub
echo "Converted -> $G1_LEROBOT_HOME/$REPO_ID"
