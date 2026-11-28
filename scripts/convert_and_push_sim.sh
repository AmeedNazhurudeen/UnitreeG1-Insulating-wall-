#!/usr/bin/env bash
# SIMULATION: convert sim episodes to a LeRobot dataset. Local only unless --push.
# Usage: scripts/convert_and_push_sim.sh [--press] [--push] [--overwrite]
#   (default)  teleop demos from the Quest in the sim (paths.data_root_sim)
#   --press    scripted press-only demos (paths.data_root_sim_press, from scripts/scripted_record_sim.sh)
source "$(dirname "$0")/common.sh"
ARGS=(); PRESS=0
for a in "$@"; do [[ "$a" == "--press" ]] && PRESS=1 || ARGS+=("$a"); done
if [[ $PRESS == 1 ]]; then
  export DATA_ROOT="$(cfg paths.data_root_sim_press)"; export REPO_ID="$(cfg dataset.hf_repo_id_sim_press)"
else
  export DATA_ROOT="$(cfg paths.data_root_sim)"; export REPO_ID="$(cfg dataset.hf_repo_id_sim)"
fi
if [[ " ${ARGS[*]-} " == *" --push "* ]]; then exec "$(dirname "$0")/convert_and_push.sh" "${ARGS[@]}"; fi
exec "$(dirname "$0")/convert_and_push.sh" --no-push ${ARGS[@]+"${ARGS[@]}"}
