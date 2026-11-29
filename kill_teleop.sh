#!/bin/bash
# Emergency kill for the teleop scripts. Does NOT replace the robot's physical remote / e-stop.
# 1) SIGKILL every teleop/locomotion process immediately (stops new walking commands).
# 2) Send a StopMove to the robot as a backup (does not change its FSM mode).
# Usage: ./kill_teleop.sh   (run from anywhere)

pkill -9 -f run_locomotion.py
pkill -9 -f teleop_hand_and_arm.py
echo "[kill_teleop] teleop processes killed (if any were running)"

PY=/home/tanay/miniconda3/envs/tv/bin/python
cd /tmp && timeout 15 "$PY" -I - <<'EOF'
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
ChannelFactoryInitialize(0, "enp8s0")
c = LocoClient(); c.SetTimeout(1.0); c.Init()
c.SetVelocity(0.0, 0.0, 0.0, duration=1.0)
c.StopMove()
print("[kill_teleop] StopMove sent; FSM:", c.GetFsmId())
EOF
echo "[kill_teleop] done. Use the physical remote if the robot is still moving."
