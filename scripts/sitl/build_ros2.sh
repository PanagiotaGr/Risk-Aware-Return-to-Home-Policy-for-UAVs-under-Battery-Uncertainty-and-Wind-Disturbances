#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4_MSGS_DIR="${PX4_MSGS_DIR:-$ROOT_DIR/.deps/px4_msgs}"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "ROS 2 Jazzy is required at /opt/ros/jazzy." >&2
  exit 2
fi
if [[ ! -f "$PX4_MSGS_DIR/package.xml" ]]; then
  echo "px4_msgs not found at $PX4_MSGS_DIR. Run scripts/sitl/prepare_dependencies.sh." >&2
  exit 2
fi

# ROS-generated setup scripts may read unset environment variables.
set +u
source /opt/ros/jazzy/setup.bash
set -u
cd "$ROOT_DIR"

PIP_BREAK_SYSTEM_PACKAGES=1 python3 -m pip install --user -e .
colcon build --symlink-install --base-paths "$ROOT_DIR/src" "$PX4_MSGS_DIR" \
  --packages-select px4_msgs risk_rth_core uav_interfaces uav_planner uav_px4 uav_bringup uav_sim \
    uav_gazebo uav_reinflearning lidar_noise_adaptive_planner

set +u
source "$ROOT_DIR/install/setup.bash"
set -u
colcon test   --base-paths "$ROOT_DIR/src" "$PX4_MSGS_DIR"   --packages-select uav_interfaces uav_planner uav_px4 uav_bringup uav_sim   --event-handlers console_direct+
colcon test-result --verbose
