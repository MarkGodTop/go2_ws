#!/usr/bin/env bash
# Safely stop all Go2 mapping / navigation / patrol background processes and send zero velocity (leaves web_monitor running independently).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
LOG_DIR="${WS_ROOT}/logs"

stop_pid_file() {
  local name="$1"
  local pid_file="${LOG_DIR}/${name}.pid"
  if [ ! -f "${pid_file}" ]; then
    return 0
  fi

  local pid
  pid="$(cat "${pid_file}" 2>/dev/null || true)"
  if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then
    echo "[INFO] Stopping ${name} launch tree (PID: ${pid})..."
    # Send SIGINT first so ROS 2 nodes shut down cleanly and safety filter publishes zero Twist
    pkill -INT -P "${pid}" 2>/dev/null || true
    kill -INT "${pid}" 2>/dev/null || true

    for _ in 1 2 3 4 5; do
      if ! kill -0 "${pid}" 2>/dev/null; then
        break
      fi
      sleep 0.5
    done

    if kill -0 "${pid}" 2>/dev/null; then
      echo "[WARN] ${name} (PID: ${pid}) still alive, sending SIGTERM..."
      pkill -TERM -P "${pid}" 2>/dev/null || true
      kill -TERM "${pid}" 2>/dev/null || true
      sleep 0.5
    fi

    if kill -0 "${pid}" 2>/dev/null; then
      echo "[WARN] Force killing ${name} (PID: ${pid})..."
      pkill -KILL -P "${pid}" 2>/dev/null || true
      kill -KILL "${pid}" 2>/dev/null || true
    fi
  fi
  rm -f "${pid_file}"
}

# 1. Pause patrol & stop launch trees cleanly
stop_pid_file "patrol"
stop_pid_file "mapping"
rm -f "${LOG_DIR}/patrol.mode"

# 2. Clean up any stray ROS 2 nodes started by this stack
STRAY_PATTERNS=(
  "ground_segmentation_filter"
  "topo_route_manager"
  "map_assets_manager"
  "nav_task_executor"
  "um982_rtk_driver"
  "rtk_fix_gate"
  "navsat_transform_node"
  "ekf_node"
  "cmd_vel_safety_filter"
  "voxel_grid_mapper"
  "voxel_localizer"
  "async_slam_toolbox_node"
  "nav2_amcl"
  "nav2_map_server"
  "nav2_controller"
  "nav2_planner"
  "nav2_recoveries"
  "nav2_bt_navigator"
  "nav2_lifecycle_manager"
  "/go2_core/go2_base"
  "cloud_accumulation"
  "pointcloud_to_laserscan_node"
)

for pat in "${STRAY_PATTERNS[@]}"; do
  pkill -INT -f "${pat}" 2>/dev/null || true
done
sleep 0.5

# 3. Best-effort zero velocity burst on /cmd_vel if ROS 2 is available
if command -v ros2 >/dev/null 2>&1; then
  # shellcheck disable=SC1091
  source "${SCRIPT_DIR}/env_foxy_cyclonedds.sh" >/dev/null 2>&1 || true
  timeout 2s ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
    >/dev/null 2>&1 || true
fi

echo "[OK] All Go2 mapping/patrol processes stopped (web_monitor untouched)."
