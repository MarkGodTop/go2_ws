#!/usr/bin/env bash
# Headless launch for Stage 1 Outdoor / Large-Park Rolling-Window Navigation Stack:
#   - Map-free rolling global_costmap (36m x 36m @ 0.10m) + 3D VoxelLayer local_costmap
#   - Sensor-agnostic 3D ground segmentation (L2 now, Mid-360 drop-in later)
#   - Topological road network manager (data/topo_graph.json + live teach recorder)
#   - Polygon geofence hard-stop guard (/keepout/zones + /keepout/cloud)
#
# Usage:
#   ./scripts/5_start_outdoor_nav.sh [localization_mode] [extra ros2 launch args...]
#   ./scripts/5_start_outdoor_nav.sh stop
#
# Examples:
#   # Airfield test with L2 + RTK EKF:
#   ./scripts/5_start_outdoor_nav.sh rtk_ekf
#   # Indoor/small-area test with L2 + voxel_localizer + static map:
#   ./scripts/5_start_outdoor_nav.sh voxel map:=/home/unitree/go2_ws/maps/patrol_map.yaml
#   # Stage 2 Park deployment with external Livox Mid-360 FAST-LIO2 + RTK:
#   ./scripts/5_start_outdoor_nav.sh lio_rtk input_cloud_topic:=/livox/lidar aux_cloud_topic:=/utlidar/cloud_deskewed ground_max_clouds:=1
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ "${1:-}" = "stop" ]; then
  exec "${SCRIPT_DIR}/3_start_patrol.sh" stop
fi

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/env_foxy_cyclonedds.sh"

LOC_MODE="${1:-rtk_ekf}"
if [ "$#" -gt 0 ]; then
  shift
fi

LOG_DIR="${GO2_WS_ROOT}/logs"
DATA_DIR="${GO2_WS_ROOT}/data"
PID_FILE="${LOG_DIR}/patrol.pid"
mkdir -p "${LOG_DIR}" "${DATA_DIR}"

if [ -f "${PID_FILE}" ] && kill -0 "$(cat "${PID_FILE}")" 2>/dev/null; then
  echo "[ERROR] Navigation pipeline already running (PID $(cat "${PID_FILE}")). Run ./scripts/5_start_outdoor_nav.sh stop first." >&2
  exit 1
fi

TS="$(date +%Y%m%d_%H%M%S)"
LOG_FILE="${LOG_DIR}/outdoor_nav_${TS}.log"

nohup ros2 launch go2_patrol_custom patrol_nav.launch.py \
  "nav_profile:=outdoor_rolling" \
  "localization_mode:=${LOC_MODE}" \
  "data_dir:=${DATA_DIR}" \
  "$@" >"${LOG_FILE}" 2>&1 &
PID=$!
echo "${PID}" >"${PID_FILE}"

echo "[OK] Outdoor Rolling-Window Nav2 + GroundSeg + TopoRouter + Geofence started (PID: ${PID})"
echo "     Loc mode: ${LOC_MODE}"
echo "     Data dir: ${DATA_DIR}"
echo "     Log:      ${LOG_FILE}"
echo "     Tail log: tail -f ${LOG_FILE}"
echo "     Start road teach-record: ros2 topic pub --once /topo/cmd std_msgs/msg/String '{\"data\": \"{\\\"req_id\\\":\\\"t1\\\",\\\"op\\\":\\\"record_start\\\",\\\"prefix\\\":\\\"R\\\",\\\"spacing_m\\\":10.0}\"}'"
echo "     Stop road teach-record:  ros2 topic pub --once /topo/cmd std_msgs/msg/String '{\"data\": \"{\\\"req_id\\\":\\\"t2\\\",\\\"op\\\":\\\"record_stop\\\"}\"}'"
echo "     Route to topo node:      ros2 topic pub --once /nav/task_cmd std_msgs/msg/String '{\"data\": \"{\\\"cmd\\\":\\\"goto_node\\\",\\\"task_id\\\":\\\"r01\\\",\\\"node_id\\\":\\\"R005\\\"}\"}'"
echo "     Monitor safety/geofence: ros2 topic echo /safety_filter/status"
echo "     Stop outdoor nav:        ./scripts/5_start_outdoor_nav.sh stop"
