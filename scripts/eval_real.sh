#!/usr/bin/env bash
# REAL ROBOT. Runs the trained policy (eval_g1.py) or the open-loop replay baseline (replay_robot.py).
# Both upstream scripts command the robot unconditionally, so this wrapper requires --i-am-supervising.
# Usage: scripts/eval_real.sh --i-am-supervising policy <run dir | pretrained_model dir>
#        scripts/eval_real.sh --i-am-supervising replay [episode]
source "$(dirname "$0")/common.sh"
require_env "$(cfg conda.train_env)"

if [[ "${1:-}" != "--i-am-supervising" ]]; then
  echo "Refusing: this moves the real G1. Pass --i-am-supervising as the first argument,"
  echo "with someone at the e-stop / remote and the area clear."; exit 2
fi
MODE="${2:?mode: policy | replay}"; shift 2

COMMON=(--repo_id="$(cfg dataset.hf_repo_id)" --root="" --frequency="$(cfg robot.frequency)"
        --arm="$(cfg robot.arm)" --ee="$(cfg robot.ee --map ee_map.eval_ee)"
        --visualization="$(cfg eval.visualization)")
cd "$(cfg paths.unitree_lerobot)"
case "$MODE" in
  policy)
    P="${1:?policy dir required}"
    [[ -d "$P/checkpoints" ]] && P="$P/checkpoints/$(cfg eval.checkpoint)/pretrained_model"
    [[ "$(cfg robot.motion)" == true ]] && COMMON+=(--motion=true)
    run python unitree_lerobot/eval_robot/eval_g1.py --policy.path="$P" --episodes="$(cfg eval.episode)" "${COMMON[@]}" ;;
  replay)
    run python unitree_lerobot/eval_robot/replay_robot.py --episodes="${1:-$(cfg eval.episode)}" "${COMMON[@]}" ;;
  *) echo "mode must be policy or replay"; exit 1 ;;
esac
echo "Now score the run:  python fill_quality/measure.py --method $MODE ..."
