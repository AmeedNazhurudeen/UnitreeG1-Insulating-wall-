#!/usr/bin/env bash
# Run a trained policy over a RECORDED episode and plot predicted vs recorded actions.
# Never touches the robot (--send_real_robot=false is fixed here on purpose).
#
#   scripts/offline_eval.sh <.../pretrained_model folder> <repo_id> [episode_index]
source "$(dirname "${BASH_SOURCE[0]}")/_common.sh"

CHECKPOINT="${1:?usage: $0 <pretrained_model dir> <repo_id> [episode]}"
REPO_ID="${2:?usage: $0 <pretrained_model dir> <repo_id> [episode]}"
EPISODE="${3:-0}"
[[ -f "$CHECKPOINT/config.json" ]] || die "no config.json in $CHECKPOINT"

OUT="$G1_TOOLKIT_ROOT/results/offline_eval/$(basename "$(dirname "$(dirname "$(dirname "$CHECKPOINT")")")")_ep$EPISODE"
mkdir -p "$OUT" && cd "$OUT"                       # the upstream script writes figure.png here
export PYTHONNOUSERSITE=1 HF_LEROBOT_HOME="$G1_LEROBOT_HOME" HF_HUB_OFFLINE=1
echo s | "$G1_LEROBOT_PYTHON" "$G1_LEROBOT_REPO/unitree_lerobot/eval_robot/eval_g1_dataset.py" \
  --policy.path="$CHECKPOINT" --repo_id="$REPO_ID" --root="" --episodes="$EPISODE" \
  --frequency=30 --arm=G1_29 --ee=inspire1 --visualization=false --send_real_robot=false
echo "Plot: $OUT/figure.png"
