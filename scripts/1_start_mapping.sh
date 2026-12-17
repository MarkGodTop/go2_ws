#!/usr/bin/env bash
# Headless background launch for Go2 EDU SLAM mapping (no automatic motion commands).
# Usage: ./scripts/1_start_mapping.sh [start_driver:=true|false]
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/env_foxy_cyclonedds.sh"

LOG_DIR="${GO2_WS_ROOT}/logs"
PID_FILE="${LOG_DIR}/mapping.pid"
mkdir -p "${LOG_DIR}"

if [ -f "${PID_FILE}" ] && kill -0 "$(cat "${PID_FILE}")" 2>/dev/null; then
  echo "[ERROR] Mapping pipeline already running (PID $(cat "${PID_FILE}")). Run ./scripts/stop_all.sh first." >&2
  exit 1
fi

TS="$(date +%Y%m%d_%H%M%S)"
LOG_FILE="${LOG_DIR}/mapping_${TS}.log"

nohup ros2 launch go2_patrol_custom mapping.launch.py "$@" >"${LOG_FILE}" 2>&1 &
PID=$!
echo "${PID}" >"${PID_FILE}"

echo "[OK] Mapping started in background (PID: ${PID})"
echo "     Log: ${LOG_FILE}"
echo "     Tail logs: tail -f ${LOG_FILE}"
echo "     Save map when done: ./scripts/2_save_map.sh patrol_map"
echo "     Stop all: ./scripts/stop_all.sh"
