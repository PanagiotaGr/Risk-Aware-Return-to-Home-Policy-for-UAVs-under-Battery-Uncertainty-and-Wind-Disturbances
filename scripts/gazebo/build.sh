#!/usr/bin/env bash
# Build the native Gazebo simulation. PX4 and px4_msgs are not needed.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

if ! command -v ros2 >/dev/null; then
  if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy not found. See docs/GAZEBO_SIMULATION.md for installation." >&2
    exit 2
  fi
  set +u; source /opt/ros/jazzy/setup.bash; set -u
fi

colcon build --base-paths src --packages-up-to uav_gazebo "$@"

if [[ "${RUN_TESTS:-false}" == true ]]; then
  packages=(uav_sim uav_planner uav_reinflearning lidar_noise_adaptive_planner)
  set +u; source install/setup.bash; set -u
  colcon test --base-paths src --packages-select "${packages[@]}"
  colcon test-result --verbose
fi
echo "Built. Next: source install/setup.bash && ros2 launch uav_gazebo rth.launch.py gui:=true"
