#!/bin/bash
# Bring leg CAN interfaces down -> up with the same options the arm uses (~/can_up.sh, ~/run.sh can):
#   sudo ip link set <name> down
#   sudo ip link set <name> type can bitrate 1000000      (everything else left at the driver default)
#   sudo ip link set <name> up
# This is also the only way out of BUS-OFF: the gs_usb adapter does not support restart-ms.
#
#   ./can_up.sh can2 can3        names are required (no default; names change when USB is re-plugged)
#   CAN_DRY=1 ./can_up.sh can2   print the commands only
#
# Prints each command before running it. sudo asks for the password once.
set -euo pipefail

if [ $# -eq 0 ]; then
  echo "사용: ./can_up.sh <이름>...   예: ./can_up.sh can0 can1   (지금 있는 이름: $(ls /sys/class/net | grep -E '^can' | tr '\n' ' '))"
  exit 2
fi

run() {
  printf '[can_up] '; printf '%q ' "$@"; printf '\n'
  [ -n "${CAN_DRY:-}" ] && return 0
  "$@"
}

for c in "$@"; do
  if [ ! -d "/sys/class/net/$c" ]; then
    echo "[can_up] $c 없음 — 어댑터 연결과 이름 확인 (ip -br link)"; exit 1
  fi
  ser=$(cat "$(dirname "$(readlink -f "/sys/class/net/$c/device")")/serial" 2>/dev/null || echo "?")
  echo "===== $c  (어댑터 시리얼 $ser)"
  run sudo ip link set "$c" down || true
  run sudo ip link set "$c" type can bitrate 1000000
  run sudo ip link set "$c" up
  [ -z "${CAN_DRY:-}" ] && ip -details -statistics link show "$c" | sed -n '1,4p;7,8p'
done
echo "[can_up] 끝. 다음: env PYTHONPATH= ~/venvs/bhl_loco/bin/python ping_legs.py --buses $*"
