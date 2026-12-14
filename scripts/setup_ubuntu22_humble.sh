#!/usr/bin/env bash
# One-click Ubuntu 22.04 + ROS 2 Humble setup, build & offline verification for ws_rh5dg2.
# Usage:
#   ./scripts/setup_ubuntu22_humble.sh              # Full install + build + test
#   ./scripts/setup_ubuntu22_humble.sh --skip-apt   # Skip apt/rosdep (build + test only)
#   ./scripts/setup_ubuntu22_humble.sh --skip-test  # Skip offline tests after build
set -eo pipefail

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SKIP_APT=0
SKIP_TEST=0

for arg in "$@"; do
  case "$arg" in
    --skip-apt) SKIP_APT=1 ;;
    --skip-test) SKIP_TEST=1 ;;
    -h|--help)
      echo "Usage: $0 [--skip-apt] [--skip-test]"
      exit 0
      ;;
    *)
      echo "Unknown option: $arg" >&2
      exit 1
      ;;
  esac
done

echo "=== [ws_rh5dg2] Ubuntu 22.04 + ROS 2 Humble Setup ==="
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "[ERROR] /opt/ros/humble/setup.bash not found. Please install ROS 2 Humble first." >&2
  exit 1
fi

if [[ "$SKIP_APT" -eq 0 ]]; then
  echo "[1/4] Installing Ubuntu 22.04 / ROS 2 Humble dependencies..."
  sudo apt-get update
  sudo apt-get install -y \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-pytest \
    python3-pyqt5 \
    python3-serial \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-rviz2

  if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init || true
  fi
  rosdep update || true

  echo "[2/4] Running rosdep install..."
  # Temporarily sanitize environment to match system ROS 2 Humble Python
  (
    export PATH=/usr/bin:/bin:/usr/sbin:/sbin
    export PYTHONNOUSERSITE=1
    unset PYTHONPATH PYTHONHOME AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH
    source /opt/ros/humble/setup.bash
    cd "$WORKSPACE_DIR"
    rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
  )
else
  echo "[1-2/4] Skipping apt & rosdep (--skip-apt)."
fi

# Check serial port permissions (dialout group)
if ! id -nG "$USER" | grep -qw dialout; then
  echo "[INFO] User '$USER' is not in the 'dialout' group (required for /dev/ttyUSB*)."
  if [[ "$SKIP_APT" -eq 0 ]]; then
    sudo usermod -aG dialout "$USER" && \
      echo "[WARN] Added '$USER' to 'dialout'. Log out & back in (or run 'newgrp dialout') before opening /dev/ttyUSB*!"
  else
    echo "[WARN] Run: sudo usermod -aG dialout $USER  (then log out and back in)."
  fi
fi

echo "[3/4] Building ws_rh5dg2 with system Python 3.10 + ROS 2 Humble..."
chmod +x "$WORKSPACE_DIR/scripts/build.sh" "$WORKSPACE_DIR/scripts/test.sh"
"$WORKSPACE_DIR/scripts/build.sh"

if [[ "$SKIP_TEST" -eq 0 ]]; then
  echo "[4/4] Running unit + offline virtual-serial ROS 2 integration tests..."
  "$WORKSPACE_DIR/scripts/test.sh"
else
  echo "[4/4] Skipping tests (--skip-test)."
fi

echo ""
echo "================================================================"
echo "[OK] ws_rh5dg2 is built and ready!"
echo "Next steps (right hand on /dev/ttyUSB0):"
echo "  source /opt/ros/humble/setup.bash"
echo "  source $WORKSPACE_DIR/install/setup.bash"
echo "  ros2 launch rh5dg2_bringup hand.launch.py side:=right port:=/dev/ttyUSB0"
echo "================================================================"
