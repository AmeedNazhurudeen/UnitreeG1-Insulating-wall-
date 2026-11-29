#!/usr/bin/env bash
# Start the teleop (Quest controllers -> G1 arms + Inspire hands), optionally recording.
#
#   scripts/launch_teleop.sh             teleop only
#   scripts/launch_teleop.sh --record    also create episodes (saved under G1_DATASET_ROOT)
#
# Before launching it checks: no teleop already running, camera server up on the robot PC,
# robot in Regular mode (501; switches Running 802 -> 501 if needed, refuses anything else).
# It never starts tracking: put the Quest on, then run  tools/teleop_ctl.py start
source "$(dirname "${BASH_SOURCE[0]}")/_common.sh"

RECORD_ARGS=()
case "${1:-}" in
  "")       ;;
  --record) RECORD_ARGS=(--record --task-dir "$G1_DATASET_ROOT" --task-name "$G1_TASK_NAME"
                         --task-goal "$G1_TASK_GOAL" --task-desc "$G1_TASK_DESC" --task-steps "$G1_TASK_STEPS") ;;
  *)        die "usage: $0 [--record]" ;;
esac

teleop_running  && die "a teleop is already running (stop it: tools/teleop_ctl.py stop)"
image_server_up || die "camera server not reachable at $G1_ROBOT_PC_IP:$G1_IMAGE_SERVER_PORT (start it on the robot PC)"
"$G1_TELEOP_PYTHON" "$G1_TOOLKIT_ROOT/tools/check_mode.py" --fix || die "robot is not ready"

LOG="$G1_TOOLKIT_ROOT/logs/teleop_$(date +%Y%m%d_%H%M%S).log"
cd "$G1_XR_TELEOP_DIR/teleop"
nohup "$G1_TELEOP_PYTHON" teleop_hand_and_arm.py \
  --arm G1_29 --ee inspire_dfx --input-mode controller --display-mode immersive \
  --img-server-ip "$G1_ROBOT_PC_IP" --network-interface "$G1_NETWORK_INTERFACE" \
  --motion --headless --ipc "${RECORD_ARGS[@]}" > "$LOG" 2>&1 &

for _ in $(seq 60); do grep -q "Press \[r\]\|Traceback" "$LOG" && break; sleep 1; done
grep -q "Press \[r\]" "$LOG" || die "teleop did not reach its ready state, see $LOG"
echo "Teleop ready (log: $LOG)."
echo "Next: Quest -> open https://<laptop>:$G1_QUEST_PORT -> Enter VR, check the robot area, then:"
echo "      tools/teleop_ctl.py start"
