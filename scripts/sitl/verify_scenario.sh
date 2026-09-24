#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SCENARIO="${1:-high_risk}"
DEPS_DIR="${DEPS_DIR:-$ROOT_DIR/.deps}"
PX4_DIR="${PX4_DIR:-$DEPS_DIR/PX4-Autopilot}"
AGENT_BIN="${AGENT_BIN:-$DEPS_DIR/Micro-XRCE-DDS-Agent/install/bin/MicroXRCEAgent}"
PX4_WORLD="${PX4_WORLD:-default}"
RESULT_DIR="${RESULT_DIR:-$ROOT_DIR/results/sitl/$SCENARIO}"
TIMEOUT_S="${TIMEOUT_S:-120}"

mkdir -p "$RESULT_DIR"
source /opt/ros/jazzy/setup.bash
source "$ROOT_DIR/install/setup.bash"
CONFIG="$(ros2 pkg prefix --share uav_bringup)/config/${SCENARIO}.yaml"

cleanup() {
  jobs -pr | xargs -r kill || true
}
trap cleanup EXIT INT TERM

"$AGENT_BIN" udp4 -p 8888 >"$RESULT_DIR/microxrce.log" 2>&1 &
(
  cd "$PX4_DIR"
  HEADLESS=1 PX4_GZ_WORLD="$PX4_WORLD" make px4_sitl gz_x500
) >"$RESULT_DIR/px4_gazebo.log" 2>&1 &

sleep 8

ros2 launch uav_bringup px4_risk_sitl.launch.py   config:="$CONFIG"   start_agent:=false   start_scenario:=true   execute_commands:=true   >"$RESULT_DIR/ros2.log" 2>&1 &

sleep 4

ros2 run uav_px4 sitl_probe --ros-args   -p timeout_s:="$TIMEOUT_S"   -p expected_action:="RETURN_HOME_DIRECT"   -p expected_px4_mode:="AUTO_RTL"   2>&1 | tee "$RESULT_DIR/probe.log"
