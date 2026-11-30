#!/usr/bin/env bash
# Record demos on the REAL robot with the game controller, through the digital twin.
# Usage: scripts/record_demos.sh [stand-back metres, default 0.30] [extra digital_twin.py args]
# Data: ~/datasets/g1_insulation_twin/slide_in/ and .../seat_press/ (one folder per phase).
set -euo pipefail
cd "$(dirname "$0")/.."
SB="${1:-0.30}"; shift || true
eval "$(conda shell.bash hook)"
conda activate tv
ls /dev/input/js* >/dev/null 2>&1 || { echo "No controller found: plug it in (ls /dev/input/js*)"; exit 1; }
ping -c1 -W1 192.168.123.164 >/dev/null 2>&1 || { echo "Robot PC2 not reachable: robot on? nmcli con up g1-robot"; exit 1; }
exec python sim/digital_twin.py --send-real --gamepad --record --stand-back "$SB" "$@"
