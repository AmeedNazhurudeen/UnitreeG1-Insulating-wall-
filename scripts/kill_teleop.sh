#!/usr/bin/env bash
# EMERGENCY: kill the teleop at once, then tell the robot to stop walking for ~3 s.
# This is NOT an e-stop. The robot's remote (damping) and unplugging the LAN cable are the
# real stops. A hard kill also skips the arms' graceful release and loses an unsaved episode.
# For a normal shutdown use:  tools/teleop_ctl.py stop
source "$(dirname "${BASH_SOURCE[0]}")/_common.sh"

pkill -9 -f teleop_hand_and_arm.py
echo "[kill_teleop] teleop processes killed (if any were running)"

cd /tmp && timeout 20 "$G1_TELEOP_PYTHON" -I - <<PY
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
ChannelFactoryInitialize(0, "$G1_NETWORK_INTERFACE")
client = LocoClient(); client.SetTimeout(1.0); client.Init()
for i in range(15):                     # repeated so one dropped message cannot leave it walking
    code = client.SetVelocity(0.0, 0.0, 0.0, duration=1.0)
    if i % 5 == 0:
        print(f"[kill_teleop] zero velocity #{i + 1} -> code {code}", flush=True)
    time.sleep(0.2)
print("[kill_teleop] done; robot mode:", client.GetFsmId())
PY
echo "[kill_teleop] Use the physical remote if the robot is still moving."
