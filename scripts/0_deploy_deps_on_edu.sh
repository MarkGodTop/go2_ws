#!/usr/bin/env bash
# Run this script ON the Go2 EDU expansion dock (Ubuntu 20.04 + ROS 2 Foxy)
# after syncing this repository from your development machine.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
UNITREE_ROS2_WS="${UNITREE_ROS2_WS:-$HOME/unitree_ros2}"
SKIP_APT=false
SKIP_UNITREE=false

for arg in "$@"; do
  case "$arg" in
    --skip-apt) SKIP_APT=true ;;
    --skip-unitree) SKIP_UNITREE=true ;;
    *) echo "Unknown option: $arg" >&2; exit 1 ;;
  esac
done

echo "[1/6] Ensuring workspace directories and ament_python marker..."
mkdir -p "${WS_ROOT}/maps" "${WS_ROOT}/logs" "${WS_ROOT}/data" "${WS_ROOT}/src/go2_patrol_custom/resource"
touch "${WS_ROOT}/src/go2_patrol_custom/resource/go2_patrol_custom"
chmod +x "${WS_ROOT}"/scripts/*.sh

if [ "${SKIP_APT}" = false ]; then
  echo "[2/6] Installing ROS 2 Foxy navigation & SLAM dependencies..."
  sudo apt-get update
  sudo apt-get install -y \
    ros-foxy-navigation2 \
    ros-foxy-nav2-bringup \
    ros-foxy-slam-toolbox \
    ros-foxy-pcl-ros \
    ros-foxy-tf-transformations \
    ros-foxy-robot-localization \
    python3-yaml \
    python3-numpy \
    python3-serial \
    python3-colcon-common-extensions
else
  echo "[2/6] Skipping apt install (--skip-apt)."
fi

if [ "${SKIP_UNITREE}" = false ]; then
  echo "[3/6] Deploying unitree_ros2 (CycloneDDS 0.10.x) at ${UNITREE_ROS2_WS}..."
  if [ ! -d "${UNITREE_ROS2_WS}" ]; then
    git clone https://github.com/unitreerobotics/unitree_ros2.git "${UNITREE_ROS2_WS}"
  fi
  if [ ! -f "${UNITREE_ROS2_WS}/cyclonedds_ws/install/setup.bash" ]; then
    echo "Building CycloneDDS 0.10.x + unitree_ros2 (ensure apt rmw-cyclonedds-cpp is NOT sourced)..."
    mkdir -p "${UNITREE_ROS2_WS}/cyclonedds_ws/src"
    if [ ! -d "${UNITREE_ROS2_WS}/cyclonedds_ws/src/rmw_cyclonedds" ]; then
      git clone https://github.com/ros2/rmw_cyclonedds -b foxy "${UNITREE_ROS2_WS}/cyclonedds_ws/src/rmw_cyclonedds"
    fi
    if [ ! -d "${UNITREE_ROS2_WS}/cyclonedds_ws/src/cyclonedds" ]; then
      git clone https://github.com/eclipse-cyclonedds/cyclonedds -b releases/0.10.x "${UNITREE_ROS2_WS}/cyclonedds_ws/src/cyclonedds"
    fi
    (
      cd "${UNITREE_ROS2_WS}/cyclonedds_ws"
      colcon build --packages-select cyclonedds
      # shellcheck disable=SC1091
      set +u
      source /opt/ros/foxy/setup.bash
      set -u
      colcon build
    )
  else
    echo "unitree_ros2 already built at ${UNITREE_ROS2_WS}/cyclonedds_ws."
  fi
else
  echo "[3/6] Skipping unitree_ros2 deployment (--skip-unitree)."
fi

echo "[4/6] Cloning upstream go2_ros2_toolbox (main branch for Foxy)..."
if [ ! -d "${WS_ROOT}/src/go2_ros2_toolbox" ]; then
  git clone --recurse-submodules -b main https://github.com/andy-zhuo-02/go2_ros2_toolbox.git "${WS_ROOT}/src/go2_ros2_toolbox"
else
  echo "go2_ros2_toolbox already exists, skipping clone."
fi

# Check cloud_accumulation.cpp (prefer event-driven max_clouds implementation)
CLOUD_ACC_CPP="${WS_ROOT}/src/go2_ros2_toolbox/go2_perception/src/cloud_accumulation.cpp"
if [ -f "${CLOUD_ACC_CPP}" ]; then
  if grep -q 'max_clouds' "${CLOUD_ACC_CPP}"; then
    echo "[OK] cloud_accumulation.cpp already uses event-driven max_clouds window."
  elif grep -q 'rclcpp::Rate rate(50\.0);' "${CLOUD_ACC_CPP}"; then
    sed -i 's/rclcpp::Rate rate(50\.0);/rclcpp::Rate rate(15.0);/' "${CLOUD_ACC_CPP}"
    echo "[PATCH] Patched cloud_accumulation.cpp publish rate: 50.0 Hz -> 15.0 Hz."
  elif grep -q 'rclcpp::Rate rate(15\.0);' "${CLOUD_ACC_CPP}"; then
    echo "[OK] cloud_accumulation.cpp publish rate is already 15.0 Hz."
  else
    echo "[WARN] Expected rate/max_clouds pattern not found in ${CLOUD_ACC_CPP}; skipping auto-patch." >&2
  fi
else
  echo "[WARN] ${CLOUD_ACC_CPP} not found; skipping cloud_accumulation check." >&2
fi

echo "[5/6] Building ROS 2 workspace..."
# shellcheck disable=SC1091
source "${WS_ROOT}/scripts/env_foxy_cyclonedds.sh"
(
  cd "${WS_ROOT}"
  colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
)

echo "[6/6] Persisting UDP receive buffer sysctl for Go2 L2 PointCloud2 + CycloneDDS..."
sudo tee /etc/sysctl.d/99-go2-cyclonedds.conf > /dev/null <<'EOF'
net.core.rmem_max = 10485760
net.core.rmem_default = 2097152
net.ipv4.ipfrag_high_thresh = 16777216
EOF
sudo sysctl --system >/dev/null
echo "[OK] Done! Optional Jetson power mode tuning on Go2 EDU:"
echo "  sudo nvpmodel -m 0"
