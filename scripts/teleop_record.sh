#!/usr/bin/env bash
# Teleoperate the G1 and record episodes. All parameters come from configs/task.yaml.
# Usage: scripts/teleop_record.sh [--sim] [--no-record] [extra teleop args...]
# Keys: r = start teleop, s = start/stop+save recording, q = quit.
source "$(dirname "$0")/common.sh"
require_env "$(cfg conda.teleop_env)"

RECORD=1; EXTRA=()
for a in "$@"; do
  case "$a" in
    --no-record) RECORD=0 ;;
    *) EXTRA+=("$a") ;;
  esac
done

IFACE="$(cfg robot.network_interface)"
ARGS=(
  --input-mode="$(cfg robot.input_mode)"
  --display-mode="$(cfg robot.display_mode)"
  --arm="$(cfg robot.arm)"
  --ee="$(cfg robot.ee)"
  --frequency="$(cfg robot.frequency)"
  --img-server-ip="$(cfg robot.img_server_ip)"
)
[[ -n "$IFACE" ]] && ARGS+=(--network-interface="$IFACE")
[[ "$(cfg robot.motion)" == true && ! " ${EXTRA[*]-} " =~ " --sim " ]] && ARGS+=(--motion)
if [[ $RECORD == 1 ]]; then
  DATA_ROOT="$(cfg paths.data_root)"; mkdir -p "$DATA_ROOT"
  ARGS+=(--record --task-dir="$DATA_ROOT"
         --task-name="$(cfg task.name)" --task-goal="$(cfg task.goal)"
         --task-desc="$(cfg task.desc)" --task-steps="$(cfg task.steps)")
  echo "Recording to: $DATA_ROOT/$(cfg task.name)/"
fi

cd "$(cfg paths.xr_teleoperate)/teleop"
run python teleop_hand_and_arm.py "${ARGS[@]}" ${EXTRA[@]+"${EXTRA[@]}"}
