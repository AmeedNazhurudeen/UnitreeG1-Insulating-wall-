#!/usr/bin/env bash
# On-site only. Puts the wired interface on the G1 robot subnet with a static IP.
# Usage: scripts/setup_network.sh <interface> [host_ip=192.168.123.2]
#        scripts/setup_network.sh --revert <interface>
# Find the interface with:  ip -br link   (the wired one, e.g. enp3s0 / eth0)
set -euo pipefail
CON_NAME="g1-robot"

if [[ "${1:-}" == "--revert" ]]; then
  IFACE="${2:?interface required}"
  sudo nmcli con down "$CON_NAME" 2>/dev/null || true
  sudo nmcli con delete "$CON_NAME"
  echo "Removed '$CON_NAME'. $IFACE is back to its previous profile."
  exit 0
fi

IFACE="${1:?usage: $0 <interface> [host_ip]}"
HOST_IP="${2:-192.168.123.2}"

ip link show "$IFACE" >/dev/null || { echo "No such interface: $IFACE"; ip -br link; exit 1; }

if nmcli -t -f NAME con show | grep -qx "$CON_NAME"; then
  sudo nmcli con mod "$CON_NAME" ifname "$IFACE" ipv4.addresses "$HOST_IP/24"
else
  sudo nmcli con add type ethernet ifname "$IFACE" con-name "$CON_NAME" \
    ipv4.method manual ipv4.addresses "$HOST_IP/24" ipv4.never-default yes ipv6.method ignore
fi
sudo nmcli con up "$CON_NAME"

echo; ip -br addr show "$IFACE"
echo; echo "Ping robot PC2 (192.168.123.164):"
ping -c 2 -W 1 192.168.123.164 || echo "  PC2 not reachable yet (robot off / cable?)"
cat <<MSG

Next:
  - set robot.network_interface: $IFACE in configs/task.yaml
  - teleimager WebRTC page:  https://192.168.123.164:60001
  - headset URL:             https://$HOST_IP:8012/?ws=wss://$HOST_IP:8012
  - Apple Vision Pro: cert SAN must include $HOST_IP (xr_teleoperate/teleop/televuer/certs/avp)
MSG
