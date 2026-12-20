#!/usr/bin/env bash
# Run the native PX4 SITL + Gazebo + ROS 2 + RTAB-Map/RViz2 pipeline locally.
# This is the local counterpart of the flight-slam-video GitHub workflow.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

source /opt/ros/jazzy/setup.bash
[[ -f install/setup.bash ]] || {
  echo "Missing install/setup.bash; run scripts/sitl/build_ros2.sh first" >&2
  exit 2
}
source install/setup.bash

export PX4_DIR="${PX4_DIR:-$ROOT/.deps/PX4-Autopilot}"
export AGENT_BIN="${AGENT_BIN:-$ROOT/.deps/Micro-XRCE-DDS-Agent/install/bin/MicroXRCEAgent}"
export PX4_WORLD="${PX4_WORLD:-registered_rgbd_lab}"
export PX4_TARGET="${PX4_TARGET:-gz_x500_depth}"
export GZ_RGB="${GZ_RGB:-/uav/rgbd_registered/image}"
export GZ_DEPTH="${GZ_DEPTH:-/uav/rgbd_registered/depth_image}"
export GZ_INFO="${GZ_INFO:-/uav/rgbd_registered/camera_info}"
export GZ_CLOCK="${GZ_CLOCK:-/clock}"
export REGISTERED_RGBD=true
export ALLOW_DISPOSABLE_PX4_MODIFICATION=true

[[ -d "$PX4_DIR" ]] || {
  echo "Missing PX4 checkout: $PX4_DIR; run scripts/sitl/prepare_dependencies.sh first" >&2
  exit 2
}
[[ -x "$AGENT_BIN" ]] || {
  echo "Missing Micro XRCE-DDS Agent: $AGENT_BIN; run scripts/sitl/prepare_dependencies.sh first" >&2
  exit 2
}

python3 scripts/sitl/prepare_registered_rgbd.py \
  --px4-dir "$PX4_DIR" \
  --output "$ROOT/results/registered-rgbd-local"

if [[ ! -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ]]; then
  (cd "$PX4_DIR" && make px4_sitl_default)
fi

exec bash scripts/sitl/flight_slam_capture.sh
