#!/usr/bin/env bash
# Unified headless launcher for Go2 EDU Navigation Stack (Indoor Static Map & Outdoor Rolling Window).
#
# Usage:
#   # Indoor static map mode (default, backwards-compatible; optional scene:=<name> -> data/<scene>/):
#   ./scripts/3_start_patrol.sh [map_yaml_path] [scene:=indoor_lab] [extra ros2 launch args...]
#   ./scripts/3_start_patrol.sh maps/patrol_map.yaml set_initial_pose:=true initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=0.0
#
#   # Outdoor / large-park rolling-window mode (map-free, 3D ground seg + topo router + geofence):
#   #   Single-antenna UM982 + 4G/CORS (fixed site datum + isolated scene data dir):
#   ./scripts/3_start_patrol.sh outdoor rtk_ekf scene:=yanhuachi rtk_datum_lat:=30.6300 rtk_datum_lon:=103.6700 rtk_datum_yaw:=0.0
#   #   Ad-hoc airfield test (auto-datum at first RTK_FIXED):
#   ./scripts/3_start_patrol.sh outdoor rtk_ekf scene:=airfield rtk_wait_for_datum:=false
#   #   Future dual-antenna UM982 upgrade (adds GPTHS heading):
#   ./scripts/3_start_patrol.sh outdoor rtk_ekf scene:=yanhuachi use_dual_antenna_heading:=true rtk_heading_offset_deg:=0.0 rtk_datum_lat:=30.6300 rtk_datum_lon:=103.6700
#   #   Indoor small-area test with L2 + voxel_localizer:
#   ./scripts/3_start_patrol.sh outdoor voxel map:=/home/unitree/go2_ws/maps/patrol_map.yaml
#   #   Stage 2 Mid-360 + FAST-LIO2 + RTK:
#   ./scripts/3_start_patrol.sh outdoor lio_rtk scene:=yanhuachi input_cloud_topic:=/livox/lidar aux_cloud_topic:=/utlidar/cloud_deskewed ground_max_clouds:=1 livox_extrinsic_xyz:="0.20 0.0 0.15"
#
#   # Stop running navigation stack:
#   ./scripts/3_start_patrol.sh stop
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ "${1:-}" = "stop" ]; then
  WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
  PID_FILE="${WS_ROOT}/logs/patrol.pid"
  MODE_FILE="${WS_ROOT}/logs/patrol.mode"
  if [ -f "${PID_FILE}" ]; then
    PID="$(cat "${PID_FILE}" 2>/dev/null || true)"
    if [ -n "${PID}" ] && kill -0 "${PID}" 2>/dev/null; then
      echo "[INFO] Stopping patrol launch tree (PID: ${PID})..."
      pkill -INT -P "${PID}" 2>/dev/null || true
      kill -INT "${PID}" 2>/dev/null || true
      for _ in 1 2 3 4 5; do
        if ! kill -0 "${PID}" 2>/dev/null; then
          break
        fi
        sleep 0.5
      done
      if kill -0 "${PID}" 2>/dev/null; then
        echo "[WARN] patrol (PID: ${PID}) still alive, sending SIGTERM..."
        pkill -TERM -P "${PID}" 2>/dev/null || true
        kill -TERM "${PID}" 2>/dev/null || true
        sleep 0.5
      fi
      if kill -0 "${PID}" 2>/dev/null; then
        echo "[WARN] Force killing patrol (PID: ${PID})..."
        pkill -KILL -P "${PID}" 2>/dev/null || true
        kill -KILL "${PID}" 2>/dev/null || true
      fi
    fi
    rm -f "${PID_FILE}" "${MODE_FILE}"
  else
    rm -f "${MODE_FILE}"
  fi

  PATROL_STRAY_PATTERNS=(
    "patrol_nav.launch.py"
    "ground_segmentation_filter"
    "topo_route_manager"
    "map_assets_manager"
    "nav_task_executor"
    "um982_rtk_driver"
    "rtk_fix_gate"
    "navsat_transform_node"
    "ekf_node"
    "cmd_vel_safety_filter"
    "voxel_localizer"
    "nav2_amcl"
    "nav2_map_server"
    "nav2_controller"
    "nav2_planner"
    "nav2_recoveries"
    "nav2_bt_navigator"
    "nav2_lifecycle_manager"
  )
  for pat in "${PATROL_STRAY_PATTERNS[@]}"; do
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

  echo "[OK] Patrol navigation stopped (web_monitor untouched)."
  exit 0
fi

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/env_foxy_cyclonedds.sh"

LOG_DIR="${GO2_WS_ROOT}/logs"
DATA_DIR="${GO2_WS_ROOT}/data"
SCENE_NAME="default"
PID_FILE="${LOG_DIR}/patrol.pid"
MODE_FILE="${LOG_DIR}/patrol.mode"
mkdir -p "${LOG_DIR}" "${DATA_DIR}"

if [ -f "${PID_FILE}" ] && kill -0 "$(cat "${PID_FILE}")" 2>/dev/null; then
  echo "[ERROR] Navigation pipeline already running (PID $(cat "${PID_FILE}")). Run ./scripts/3_start_patrol.sh stop or ./scripts/stop_all.sh first." >&2
  exit 1
fi

# Extract optional scene:=<name> (maps to data/<name>/) or explicit data_dir:=<path>
# so each venue (indoor, airfield, yanhuachi park) keeps isolated waypoints/keepout/topo_graph.
FILTERED_ARGS=()
for arg in "$@"; do
  case "${arg}" in
    scene:=*)
      SCENE_VAL="${arg#scene:=}"
      if [[ ! "${SCENE_VAL}" =~ ^[A-Za-z0-9_-]{1,64}$ ]]; then
        echo "[ERROR] Invalid scene name '${SCENE_VAL}' (use only A-Z, a-z, 0-9, _, -)." >&2
        exit 1
      fi
      SCENE_NAME="${SCENE_VAL}"
      DATA_DIR="${GO2_WS_ROOT}/data/${SCENE_NAME}"
      ;;
    data_dir:=*)
      DATA_DIR="${arg#data_dir:=}"
      SCENE_NAME="custom"
      ;;
    *)
      FILTERED_ARGS+=("${arg}")
      ;;
  esac
done
set -- "${FILTERED_ARGS[@]}"
mkdir -p "${DATA_DIR}"

TS="$(date +%Y%m%d_%H%M%S)"

if [ "${1:-}" = "outdoor" ]; then
  shift
  LOC_MODE="rtk_ekf"
  if [ "$#" -gt 0 ] && [[ "$1" != *":="* ]]; then
    LOC_MODE="$1"
    shift
  fi

  LOG_FILE="${LOG_DIR}/outdoor_nav_${TS}.log"
  nohup ros2 launch go2_patrol_custom patrol_nav.launch.py \
    "nav_profile:=outdoor_rolling" \
    "localization_mode:=${LOC_MODE}" \
    "data_dir:=${DATA_DIR}" \
    "$@" >"${LOG_FILE}" 2>&1 &
  PID=$!
  echo "${PID}" >"${PID_FILE}"
  echo "outdoor_nav" >"${MODE_FILE}"

  echo "[OK] Outdoor Rolling-Window Nav2 + GroundSeg + TopoRouter + Geofence started (PID: ${PID})"
  echo "     Profile:  outdoor_rolling (loc=${LOC_MODE})"
  echo "     Scene:    ${SCENE_NAME} -> ${DATA_DIR}"
  echo "     Log:      ${LOG_FILE}"
  echo "     Tail log: tail -f ${LOG_FILE}"
  echo "     Start road teach-record: ros2 topic pub --once /topo/cmd std_msgs/msg/String '{\"data\": \"{\\\"req_id\\\":\\\"t1\\\",\\\"op\\\":\\\"record_start\\\",\\\"prefix\\\":\\\"R\\\",\\\"spacing_m\\\":10.0}\"}'"
  echo "     Stop road teach-record:  ros2 topic pub --once /topo/cmd std_msgs/msg/String '{\"data\": \"{\\\"req_id\\\":\\\"t2\\\",\\\"op\\\":\\\"record_stop\\\"}\"}'"
  echo "     Route to topo node:      ros2 topic pub --once /nav/task_cmd std_msgs/msg/String '{\"data\": \"{\\\"cmd\\\":\\\"goto_node\\\",\\\"task_id\\\":\\\"r01\\\",\\\"node_id\\\":\\\"R005\\\"}\"}'"
  echo "     Monitor safety/geofence: ros2 topic echo /safety_filter/status"
  echo "     Stop patrol:             ./scripts/3_start_patrol.sh stop"
  exit 0
fi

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
  echo "        Run ./scripts/1_start_mapping.sh and ./scripts/2_save_map.sh first," >&2
  echo "        or launch map-free outdoor mode: ./scripts/3_start_patrol.sh outdoor rtk_ekf" >&2
  exit 1
fi

LOG_FILE="${LOG_DIR}/patrol_${TS}.log"

nohup ros2 launch go2_patrol_custom patrol_nav.launch.py \
  "nav_profile:=indoor_static" \
  "map:=${MAP_PATH}" \
  "data_dir:=${DATA_DIR}" \
  "$@" >"${LOG_FILE}" 2>&1 &
PID=$!
echo "${PID}" >"${PID_FILE}"
echo "patrol" >"${MODE_FILE}"

echo "[OK] Indoor Localization + Nav2 + MapAssets + Task Executor started (PID: ${PID})"
echo "     Profile:  indoor_static"
echo "     Scene:    ${SCENE_NAME} -> ${DATA_DIR}"
echo "     Map:      ${MAP_PATH}"
echo "     Log:      ${LOG_FILE}"
echo "     Tail log: tail -f ${LOG_FILE}"
echo "     Monitor task status: ros2 topic echo /nav/task_status"
echo "     Monitor robot pose:  ros2 topic echo /robot/pose"
echo "     Stop patrol:         ./scripts/3_start_patrol.sh stop"
echo "     Stop all:            ./scripts/stop_all.sh"
