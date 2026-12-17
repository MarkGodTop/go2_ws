#!/usr/bin/env bash
# Headless background launch for AMCL localization + pedestrian-aware Nav2 + safety filter + patrol.
# Usage:
#   ./scripts/3_start_patrol.sh [map_yaml_path] [extra ros2 launch args...]
# Example (verify AMCL first, then trigger patrol manually):
#   ./scripts/3_start_patrol.sh maps/patrol_map.yaml
#   ros2 topic pub --once /patrol/command std_msgs/msg/String "{data: 'start'}"
# Example (auto-start patrol on fixed dock):
#   ./scripts/3_start_patrol.sh maps/patrol_map.yaml patrol_auto_start:=true
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/env_foxy_cyclonedds.sh"

MAP_ARG="${1:-${GO2_WS_ROOT}/maps/patrol_map.yaml}"
if [ "$#" -gt 0 ]; then
  shift
fi

# Resolve relative map path against workspace root
if [[ "${MAP_ARG}" != /* ]]; then
  MAP_PATH="${GO2_WS_ROOT}/${MAP_ARG}"
else
  MAP_PATH="${MAP_ARG}"
fi

if [ ! -f "${MAP_PATH}" ]; then
  echo "[ERROR] Map YAML not found: ${MAP_PATH}" >&2
  echo "        Run ./scripts/1_start_mapping.sh and ./scripts/2_save_map.sh first." >&2
  exit 1
fi

LOG_DIR="${GO2_WS_ROOT}/logs"
PID_FILE="${LOG_DIR}/patrol.pid"
mkdir -p "${LOG_DIR}"

if [ -f "${PID_FILE}" ] && kill -0 "$(cat "${PID_FILE}")" 2>/dev/null; then
  echo "[ERROR] Patrol pipeline already running (PID $(cat "${PID_FILE}")). Run ./scripts/stop_all.sh first." >&2
  exit 1
fi

TS="$(date +%Y%m%d_%H%M%S)"
LOG_FILE="${LOG_DIR}/patrol_${TS}.log"

nohup ros2 launch go2_patrol_custom patrol_nav.launch.py \
  "map:=${MAP_PATH}" \
  "$@" >"${LOG_FILE}" 2>&1 &
PID=$!
echo "${PID}" >"${PID_FILE}"

echo "[OK] Localization + Nav2 + Patrol started in background (PID: ${PID})"
echo "     Map: ${MAP_PATH}"
echo "     Log: ${LOG_FILE}"
echo "     Tail logs: tail -f ${LOG_FILE}"
echo "     Monitor status: ros2 topic echo /patrol/status"
echo "     Start patrol (after AMCL check): ros2 topic pub --once /patrol/command std_msgs/msg/String \"{data: 'start'}\""
echo "     Pause patrol: ros2 topic pub --once /patrol/command std_msgs/msg/String \"{data: 'pause'}\""
echo "     Stop all: ./scripts/stop_all.sh"
