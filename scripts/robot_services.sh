#!/usr/bin/env bash
# Start / stop / check the two services teleop needs on the robot's PC2 (192.168.123.164). Moves nothing:
#   - teleimager-server (v2.0.8, conda env teleimager_v2): head camera -> ZMQ port 55555 (config: ~/.config/teleimager/teleimager_server.yaml,
#     source: robot/teleimager_server.yaml in this repo)
#   - inspire_g1 (Unitree DFX service): rt/inspire/state out, rt/inspire/cmd in. It only moves a finger when teleop sends a command.
# Usage: scripts/robot_services.sh start|stop|status       (asks for the robot password: once for ssh, once for sudo)
set -euo pipefail
R="${ROBOT_USER:-unitree}@${ROBOT_IP:-192.168.123.164}"
case "${1:-status}" in
  start)
    # the check is the listening port / exact process name, so the remote shell cannot match itself
    ssh -t "$R" 'ss -ltn | grep -q ":55555 " && echo "camera server already running" ||
        { (cd /home/unitree && setsid nohup /home/unitree/miniconda3/envs/teleimager_v2/bin/teleimager-server > /home/unitree/teleimager_v2.log 2>&1 < /dev/null &); echo "camera server started"; }
      pgrep -x inspire_g1 > /dev/null && echo "inspire service already running" ||
        { sudo sh -c "cd /home/unitree/DFX_inspire_service/build && (setsid nohup ./inspire_g1 --network eth0 >> /home/unitree/inspire_g1.log 2>&1 < /dev/null &)"; echo "inspire service started"; }'
    ;;
  stop)
    ssh -t "$R" 'sudo pkill -x inspire_g1; pkill -f "[t]eleimager_v2/bin/teleimager-server"; echo stopped'
    ;;
  status)
    ssh "$R" 'date; ss -ltn | grep -E ":(55555|60000) " | awk "{print \"listening:\", \$4}"; pgrep -x inspire_g1 > /dev/null && echo "inspire_g1: running" || echo "inspire_g1: NOT running"'
    ;;
  *) echo "usage: $0 start|stop|status"; exit 1 ;;
esac
