#!/usr/bin/env bash
# Sourced by every script here: loads config/settings.env and defines small helpers.

G1_TOOLKIT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export G1_TOOLKIT_ROOT
set -a
source "$G1_TOOLKIT_ROOT/config/settings.env"
set +a

die() { echo "ERROR: $*" >&2; exit 1; }

teleop_running()  { pgrep -f "[t]eleop_hand_and_arm.py" > /dev/null; }
image_server_up() { timeout 3 bash -c "echo > /dev/tcp/$G1_ROBOT_PC_IP/$G1_IMAGE_SERVER_PORT" 2> /dev/null; }
