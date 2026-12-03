#!/bin/bash
# can0 を立ち上げる（仕様書 §7）。root が要るので launch には入れていない。
# インターフェース名とビットレートは config/params.yaml（can_bridge_node の
# can_interface / can_bitrate）から読む。
# 使い方：./src/robot_bringup/scripts/can_up.sh [params.yaml のパス]
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PARAMS="${1:-$SCRIPT_DIR/../config/params.yaml}"

read -r IFACE BITRATE < <(python3 - "$PARAMS" <<'PY'
import sys, yaml
p = yaml.safe_load(open(sys.argv[1]))['can_bridge_node']['ros__parameters']
print(p['can_interface'], p['can_bitrate'])
PY
)

echo "params: $PARAMS"
echo "interface=$IFACE bitrate=$BITRATE"
sudo ip link set "$IFACE" down
sudo ip link set "$IFACE" up type can bitrate "$BITRATE"
ip -details link show "$IFACE"
