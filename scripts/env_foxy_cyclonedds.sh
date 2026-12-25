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

_GO2_CYCLONE_INTERNAL=""
if [ -r /proc/sys/net/core/rmem_max ]; then
  _GO2_RMEM_MAX="$(cat /proc/sys/net/core/rmem_max 2>/dev/null || echo 0)"
  if [ "${_GO2_RMEM_MAX}" -ge 10485760 ] 2>/dev/null; then
    _GO2_CYCLONE_INTERNAL="<Internal><SocketReceiveBufferSize min=\"10MB\"/></Internal>"
  else
    echo "[WARN] net.core.rmem_max=${_GO2_RMEM_MAX} (<10MB); /utlidar/cloud_deskewed may drop UDP frames. Apply /etc/sysctl.d/99-go2-cyclonedds.conf." >&2
  fi
  unset _GO2_RMEM_MAX
fi

export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${GO2_NET_IFACE}\" priority=\"default\" multicast=\"default\" /></Interfaces></General>${_GO2_CYCLONE_INTERNAL}</Domain></CycloneDDS>"
unset _GO2_CYCLONE_INTERNAL
