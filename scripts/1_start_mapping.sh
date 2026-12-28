#!/usr/bin/env bash
# Headless background launch for Go2 EDU SLAM mapping.
# Default enables low-speed Nav2 obstacle-avoidance navigation (enable_nav:=true) for Web click-to-map;
# pass enable_nav:=false for pure manual teleop mapping without Nav2.
# Usage:
#   ./scripts/1_start_mapping.sh [mapper_mode:=voxel|slam_toolbox] [enable_nav:=true|false] [start_driver:=true|false]
#   ./scripts/1_start_mapping.sh stop
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ "${1:-}" = "stop" ]; then
  WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
  PID_FILE="${WS_ROOT}/logs/mapping.pid"
  if [ -f "${PID_FILE}" ]; then
    PID="$(cat "${PID_FILE}" 2>/dev/null || true)"
    if [ -n "${PID}" ] && kill -0 "${PID}" 2>/dev/null; then
      echo "[INFO] Stopping mapping launch tree (PID: ${PID})..."
      pkill -INT -P "${PID}" 2>/dev/null || true
      kill -INT "${PID}" 2>/dev/null || true
      for _ in 1 2 3 4 5; do
        if ! kill -0 "${PID}" 2>/dev/null; then
          break
        fi
        sleep 0.5
      done
      if kill -0 "${PID}" 2>/dev/null; then
        echo "[WARN] mapping (PID: ${PID}) still alive, sending SIGTERM..."
        pkill -TERM -P "${PID}" 2>/dev/null || true
        kill -TERM "${PID}" 2>/dev/null || true
        sleep 0.5
      fi
      if kill -0 "${PID}" 2>/dev/null; then
        echo "[WARN] Force killing mapping (PID: ${PID})..."
        pkill -KILL -P "${PID}" 2>/dev/null || true
        kill -KILL "${PID}" 2>/dev/null || true
      fi
    fi
    rm -f "${PID_FILE}"
  fi
  MAPPING_STRAY_PATTERNS=(
    "mapping.launch.py"
    "voxel_grid_mapper"
    "async_slam_toolbox_node"
    "nav_task_executor"
    "cmd_vel_safety_filter"
    "nav2_controller"
    "nav2_planner"
    "nav2_recoveries"
    "nav2_bt_navigator"
    "nav2_lifecycle_manager"
  )
  for pat in "${MAPPING_STRAY_PATTERNS[@]}"; do
    pkill -INT -f "${pat}" 2>/dev/null || true
  done
  sleep 0.5

  if command -v ros2 >/dev/null 2>&1; then
    # shellcheck disable=SC1091
    source "${SCRIPT_DIR}/env_foxy_cyclonedds.sh" >/dev/null 2>&1 || true
    timeout 2s ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
      "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
      >/dev/null 2>&1 || true
  fi

  echo "[OK] Mapping stopped (web_monitor untouched)."
  exit 0
fi

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/env_foxy_cyclonedds.sh"

LOG_DIR="${GO2_WS_ROOT}/logs"
PID_FILE="${LOG_DIR}/mapping.pid"
PATROL_PID_FILE="${LOG_DIR}/patrol.pid"
mkdir -p "${LOG_DIR}"

if [ -f "${PATROL_PID_FILE}" ] && kill -0 "$(cat "${PATROL_PID_FILE}")" 2>/dev/null; then
  echo "[ERROR] Navigation/patrol pipeline is currently running (PID $(cat "${PATROL_PID_FILE}")). Run ./scripts/3_start_patrol.sh stop first." >&2
  exit 1
fi

if [ -f "${PID_FILE}" ] && kill -0 "$(cat "${PID_FILE}")" 2>/dev/null; then
  echo "[ERROR] Mapping pipeline already running (PID $(cat "${PID_FILE}")). Run ./scripts/1_start_mapping.sh stop or ./scripts/stop_all.sh first." >&2
  exit 1
fi

TS="$(date +%Y%m%d_%H%M%S)"
LOG_FILE="${LOG_DIR}/mapping_${TS}.log"

nohup ros2 launch go2_patrol_custom mapping.launch.py "$@" >"${LOG_FILE}" 2>&1 &
PID=$!
echo "${PID}" >"${PID_FILE}"

echo "[OK] Mapping started in background (PID: ${PID})"
echo "     Mode: default enable_nav:=true (Web click-to-map + low-speed obstacle avoidance; pass enable_nav:=false for teleop-only)"
echo "     Log: ${LOG_FILE}"
echo "     Tail logs: tail -f ${LOG_FILE}"
echo "     Web console (port 8766): ./scripts/4_start_web_monitor.sh"
echo "     Save map when done: ./scripts/2_save_map.sh patrol_map"
echo "     Stop mapping: ./scripts/1_start_mapping.sh stop"
echo "     Stop all: ./scripts/stop_all.sh"
