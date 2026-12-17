#!/usr/bin/env bash
# Common ROS 2 Foxy + Unitree CycloneDDS environment setup for Go2 EDU (eth0).
# Usage: source scripts/env_foxy_cyclonedds.sh

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GO2_WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
export GO2_NET_IFACE="${GO2_NET_IFACE:-eth0}"
export UNITREE_ROS2_WS="${UNITREE_ROS2_WS:-$HOME/unitree_ros2}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"

# Temporarily disable nounset (-u) while sourcing ROS 2 setup scripts
_GO2_HAD_NOUNSET=0
case "$-" in
  *u*) _GO2_HAD_NOUNSET=1; set +u ;;
esac

if [ -f "/opt/ros/foxy/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "/opt/ros/foxy/setup.bash"
else
  echo "[WARN] /opt/ros/foxy/setup.bash not found (are you on the dev machine?)." >&2
fi

if [ -f "${UNITREE_ROS2_WS}/cyclonedds_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${UNITREE_ROS2_WS}/cyclonedds_ws/install/setup.bash"
else
  echo "[WARN] ${UNITREE_ROS2_WS}/cyclonedds_ws/install/setup.bash not found." >&2
  echo "[WARN] Run scripts/0_deploy_deps_on_edu.sh on Go2 EDU to deploy unitree_ros2 (CycloneDDS 0.10.x)." >&2
fi

if [ -f "${GO2_WS_ROOT}/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${GO2_WS_ROOT}/install/setup.bash"
fi

if [ "${_GO2_HAD_NOUNSET}" -eq 1 ]; then
  set -u
fi
unset _GO2_HAD_NOUNSET

export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${GO2_NET_IFACE}\" priority=\"default\" multicast=\"default\" /></Interfaces></General></Domain></CycloneDDS>"
