#!/usr/bin/env bash
# SIMULATION: teleoperate the MuJoCo G1 with the Quest and record episodes. Never touches the real robot.
# Real-robot counterpart: scripts/teleop_record.sh. Parameters come from configs/task.yaml.
# Usage: scripts/teleop_record_sim.sh [--no-record] [extra teleop_sim.py args, e.g. --task press | --fake-tele --episodes 3]
# Keys: r = start following your hands, s = start/stop+save episode, x = reset scene, q = quit.
source "$(dirname "$0")/common.sh"
require_env "$(cfg conda.teleop_env)"

RECORD=1; EXTRA=()
for a in "$@"; do
  case "$a" in
    --no-record) RECORD=0 ;;
    *) EXTRA+=("$a") ;;
  esac
done

SIM="$REPO_DIR"
[[ -f "$SIM/sim/teleop_sim.py" ]] || { echo "No sim at $SIM (incomplete checkout?)"; exit 1; }
ARGS=(--frequency="$(cfg robot.frequency)" --display-mode="$(cfg robot.display_mode)")
if [[ $RECORD == 1 ]]; then
  DATA_ROOT="$(cfg paths.data_root_sim)"; mkdir -p "$DATA_ROOT"
  ARGS+=(--record --task-dir="$DATA_ROOT"
         --task-name="$(cfg task.name)" --task-goal="$(cfg task.goal)"
         --task-desc="$(cfg task.desc)" --task-steps="$(cfg task.steps)")
  echo "Recording SIM episodes to: $DATA_ROOT/$(cfg task.name)/"
fi
run python "$SIM/sim/teleop_sim.py" "${ARGS[@]}" ${EXTRA[@]+"${EXTRA[@]}"}
