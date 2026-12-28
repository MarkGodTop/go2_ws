#!/usr/bin/env bash
# Save current /map from slam_toolbox into maps/<map_name>.{pgm,yaml}.
# Usage: ./scripts/2_save_map.sh [map_name | stop]
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ "${1:-}" = "stop" ]; then
  pkill -INT -f "map_saver_cli" 2>/dev/null || true
  pkill -INT -f "serialize_map" 2>/dev/null || true
  sleep 0.5
  pkill -TERM -f "map_saver_cli" 2>/dev/null || true
  pkill -TERM -f "serialize_map" 2>/dev/null || true
  echo "[OK] Map saving process stopped."
  exit 0
fi

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/env_foxy_cyclonedds.sh"

MAP_NAME="${1:-patrol_map}"
MAP_DIR="${GO2_WS_ROOT}/maps"
mkdir -p "${MAP_DIR}"
MAP_PREFIX="${MAP_DIR}/${MAP_NAME}"

echo "[INFO] Saving occupancy grid map to ${MAP_PREFIX}.{pgm,yaml} ..."
ros2 run nav2_map_server map_saver_cli -f "${MAP_PREFIX}" --ros-args -p map_subscribe_transient_local:=true

if ros2 service list 2>/dev/null | grep -qx "/slam_toolbox/serialize_map"; then
  echo "[INFO] Also requesting slam_toolbox posegraph serialization (optional backup)..."
  timeout 8s ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '${MAP_PREFIX}'}" || echo "[WARN] Posegraph serialization skipped."
fi

echo "[OK] Map saved:"
ls -lh "${MAP_PREFIX}".*
