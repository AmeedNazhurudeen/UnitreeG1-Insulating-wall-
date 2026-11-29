#!/usr/bin/env bash
# Run the toolkit's tests (no robot, no GPU needed).
source "$(dirname "${BASH_SOURCE[0]}")/_common.sh"
cd "$G1_TOOLKIT_ROOT" && python3 -m unittest discover -s tests -v
