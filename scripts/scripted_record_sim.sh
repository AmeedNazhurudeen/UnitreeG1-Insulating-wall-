#!/usr/bin/env bash
# SIMULATION, NO HEADSET: scripted demonstrations of seating and pressing a loosely placed batt (soft by default).
# Records in the same episode format as teleop_record_sim.sh, to paths.data_root_sim_press (never mixed with teleop demos).
# Usage: scripts/scripted_record_sim.sh [--episodes N] [--batt soft|rigid] [--seed S] [--no-record]
# The soft batt runs ~4-5x slower than real time: about 2 min per episode (rigid: ~5 s).
source "$(dirname "$0")/common.sh"
require_env "$(cfg conda.teleop_env)"
SIM="$REPO_DIR"
[[ -f "$SIM/sim/scripted_demo.py" ]] || { echo "No sim at $SIM (incomplete checkout?)"; exit 1; }
DATA_ROOT="$(cfg paths.data_root_sim_press)"; mkdir -p "$DATA_ROOT"
run python "$SIM/sim/scripted_demo.py" --task-dir="$DATA_ROOT" --task-name="$(cfg task.name)" \
  --frequency="$(cfg robot.frequency)" "$@"
