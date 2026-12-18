#!/usr/bin/env bash
# Headless background launch for localization (AMCL or reserved RTK+EKF) + Nav2
# + safety filter + unified map assets manager + single-waypoint task executor.
# Usage:
#   ./scripts/3_start_patrol.sh [map_yaml_path] [extra ros2 launch args...]
# Examples:
#   ./scripts/3_start_patrol.sh maps/patrol_map.yaml
#   ./scripts/3_start_patrol.sh maps/patrol_map.yaml set_initial_pose:=true initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=0.0
#   ./scripts/3_start_patrol.sh maps/patrol_map.yaml localization_mode:=rtk_ekf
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
DATA_DIR="${GO2_WS_ROOT}/data"
PID_FILE="${LOG_DIR}/patrol.pid"
mkdir -p "${LOG_DIR}" "${DATA_DIR}"

if [ -f "${PID_FILE}" ] && kill -0 "$(cat "${PID_FILE}")" 2>/dev/null; then
  echo "[ERROR] Navigation pipeline already running (PID $(cat "${PID_FILE}")). Run ./scripts/stop_all.sh first." >&2
  exit 1
fi

TS="$(date +%Y%m%d_%H%M%S)"
LOG_FILE="${LOG_DIR}/patrol_${TS}.log"

nohup ros2 launch go2_patrol_custom patrol_nav.launch.py \
  "map:=${MAP_PATH}" \
  "data_dir:=${DATA_DIR}" \
  "$@" >"${LOG_FILE}" 2>&1 &
PID=$!
echo "${PID}" >"${PID_FILE}"

echo "[OK] Localization + Nav2 + MapAssets + Single-Point Executor started (PID: ${PID})"
echo "     Map:      ${MAP_PATH}"
echo "     Data dir: ${DATA_DIR}"
echo "     Log:      ${LOG_FILE}"
echo "     Tail log: tail -f ${LOG_FILE}"
echo "     Monitor task status: ros2 topic echo /nav/task_status"
echo "     Monitor robot pose:  ros2 topic echo /robot/pose"
echo "     Save waypoint (P1):  ros2 topic pub --once /waypoints/cmd std_msgs/msg/String '{\"data\": \"{\\\"req_id\\\":\\\"r1\\\",\\\"op\\\":\\\"upsert\\\",\\\"waypoint\\\":{\\\"name\\\":\\\"P1\\\",\\\"x\\\":1.2,\\\"y\\\":0.5,\\\"yaw\\\":0.0}}\"}'"
echo "     Add keepout zone:    ros2 topic pub --once /keepout/cmd std_msgs/msg/String '{\"data\": \"{\\\"req_id\\\":\\\"k1\\\",\\\"op\\\":\\\"upsert\\\",\\\"zone\\\":{\\\"id\\\":\\\"z1\\\",\\\"name\\\":\\\"zone1\\\",\\\"points\\\":[[0.5,0.5],[1.5,0.5],[1.5,1.5],[0.5,1.5]]}}\"}'"
echo "     Send single goto:    ros2 topic pub --once /nav/task_cmd std_msgs/msg/String '{\"data\": \"{\\\"cmd\\\":\\\"goto\\\",\\\"task_id\\\":\\\"t01\\\",\\\"waypoint_name\\\":\\\"P1\\\",\\\"timeout_sec\\\":60.0}\"}'"
echo "     Stop all:            ./scripts/stop_all.sh"
