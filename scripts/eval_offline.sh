#!/usr/bin/env bash
# Offline eval: run the policy on a recorded episode and compare to ground truth. Never moves the robot.
# Usage: scripts/eval_offline.sh <train_run_dir | pretrained_model dir> [episode]
#        REPO_ID=other/dataset scripts/eval_offline.sh ...   (evaluate on a different dataset)
source "$(dirname "$0")/common.sh"
require_env "$(cfg conda.train_env)"

P="${1:?usage: $0 <run dir or pretrained_model dir> [episode]}"
[[ -d "$P/checkpoints" ]] && P="$P/checkpoints/$(cfg eval.checkpoint)/pretrained_model"
[[ -f "$P/config.json" ]] || { echo "No config.json in $P"; exit 1; }

EP="${2:-$(cfg eval.episode)}"
OUT="$REPO_DIR/results/offline_eval/$(basename "$(dirname "$(dirname "$(dirname "$P")")")")_ep${EP}"
mkdir -p "$OUT"; cd "$OUT"    # upstream writes figure.png into the current directory
# upstream waits for 's' on stdin before starting; with --send_real_robot=false it never touches the robot
echo s | run python "$(cfg paths.unitree_lerobot)/unitree_lerobot/eval_robot/eval_g1_dataset.py" \
  --policy.path="$P" --repo_id="${REPO_ID:-$(cfg dataset.hf_repo_id)}" --root="" \
  --episodes="$EP" --frequency="$(cfg robot.frequency)" \
  --arm="$(cfg robot.arm)" --ee="$(cfg robot.ee --map ee_map.eval_ee)" \
  --visualization="$(cfg eval.visualization)" --send_real_robot=false
echo "Predicted vs ground-truth plot: $OUT/figure.png"
