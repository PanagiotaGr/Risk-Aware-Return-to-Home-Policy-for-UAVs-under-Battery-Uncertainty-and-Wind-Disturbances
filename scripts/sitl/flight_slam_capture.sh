#!/usr/bin/env bash
# Concurrent native RTL flight and independent RGB-D SLAM observation.
# Requires a separately verified registered camera stream, never guesses topics.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
: "${GZ_RGB:?Supply actual registered RGB topic}"
: "${GZ_DEPTH:?Supply registered depth topic}"
: "${GZ_INFO:?Supply matching camera info topic}"
: "${GZ_CLOCK:?Supply actual Gazebo clock topic}"
[[ "${REGISTERED_RGBD:-false}" == true ]] || {
  echo "RGB-D registration has not been independently confirmed" >&2; exit 2;
}
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
export GZ_PARTITION="flight_slam_${GITHUB_RUN_ID:-$$}"
export PX4_TARGET=gz_x500_depth
export PX4_GZ_FOLLOW=1
export PX4_GZ_FOLLOW_OFFSET_X=-1.8 PX4_GZ_FOLLOW_OFFSET_Y=-2.2 PX4_GZ_FOLLOW_OFFSET_Z=1.5
export REQUIRE_HOME_DISARM=true
mkdir -p results/flight_slam
if [[ -n "${FLIGHT_SLAM_OUTPUT:-}" ]]; then
  OUT="$FLIGHT_SLAM_OUTPUT"
  mkdir -p "$OUT"
  [[ ! -e "$OUT/revision.txt" ]] || { echo "Use a fresh output directory" >&2; exit 2; }
else
  OUT="$(mktemp -d "$ROOT/results/flight_slam/run.XXXXXX")"
fi
OUT="$(cd "$OUT" && pwd)"
export RESULT_DIR="$OUT/flight"
export PERCEPTION_READY_FILE="$OUT/perception.ready"
mkdir -p "$RESULT_DIR"
git rev-parse HEAD > "$OUT/revision.txt"
cleanup() {
  for pid in ${bag_pid:-} ${probe_pid:-} ${slam_pid:-} ${flight_pid:-}; do
    kill -INT "$pid" 2>/dev/null || true
  done
  for attempt in $(seq 1 10); do
    alive=0
    for pid in ${bag_pid:-} ${probe_pid:-} ${slam_pid:-} ${flight_pid:-}; do
      if kill -0 "$pid" 2>/dev/null; then alive=1; fi
    done
    [[ "$alive" == 0 ]] && break
    sleep 1
  done
  for pid in ${bag_pid:-} ${probe_pid:-} ${slam_pid:-} ${flight_pid:-}; do
    kill -TERM "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
  echo "Evidence: $OUT"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
bash scripts/sitl/verify_scenario.sh "${SITL_SCENARIO:-high_risk}" > "$OUT/flight-verifier.log" 2>&1 &
flight_pid=$!
ready=0
for attempt in $(seq 1 90); do
  gz topic -l > "$OUT/gazebo-topics.txt" || true
  if [[ "$GZ_CLOCK" == auto ]]; then
    if grep -Fxq /clock "$OUT/gazebo-topics.txt"; then GZ_CLOCK=/clock
    elif grep -Fxq "/world/${PX4_WORLD:-default}/clock" "$OUT/gazebo-topics.txt"; then
      GZ_CLOCK="/world/${PX4_WORLD:-default}/clock"
    fi
  fi
  if grep -Fxq "$GZ_RGB" "$OUT/gazebo-topics.txt" &&
     grep -Fxq "$GZ_DEPTH" "$OUT/gazebo-topics.txt" &&
     grep -Fxq "$GZ_INFO" "$OUT/gazebo-topics.txt" &&
     grep -Fxq "$GZ_CLOCK" "$OUT/gazebo-topics.txt"; then ready=1; break; fi
  kill -0 "$flight_pid" || exit 1
  sleep 1
done
[[ "$ready" == 1 ]] || { cat "$OUT/gazebo-topics.txt"; exit 1; }
printf '%s\n' "$GZ_RGB" "$GZ_DEPTH" "$GZ_INFO" "$GZ_CLOCK" > "$OUT/confirmed-topics.txt"
ros2 launch uav_bringup rgbd_slam.launch.py \
  gz_rgb:="$GZ_RGB" gz_depth:="$GZ_DEPTH" gz_info:="$GZ_INFO" gz_clock:="$GZ_CLOCK" \
  registered_rgbd:=true database_path:="$OUT/map.db" \
  rviz:="${SLAM_RVIZ:-false}" rviz_profile:=rgbd_flight > "$OUT/slam.log" 2>&1 &
slam_pid=$!
ros2 bag record -o "$OUT/bag" /clock /tf /tf_static /uav/slam/odom \
  /uav/slam/odom_info /uav/slam/cloud_map /uav/slam/rgb/camera_info \
  /uav/state /uav/battery /uav/wind /uav/mission_supervisor/decision \
  /fmu/out/battery_status_v1 /fmu/out/failsafe_flags /fmu/out/vehicle_status_v1 \
  /fmu/out/vehicle_command_ack \
  > "$OUT/bag.log" 2>&1 &
bag_pid=$!
# Require actual camera messages before allowing the existing flight scenario.
for topic in /uav/slam/rgb/image /uav/slam/depth/image /uav/slam/rgb/camera_info; do
  timeout 15 ros2 topic echo --once --qos-reliability best_effort "$topic" --field header \
    >> "$OUT/perception-ready.log" 2>&1
done
kill -0 "$slam_pid" "$bag_pid"
python3 scripts/sitl/slam_probe.py --scope px4_camera --seconds "${PERCEPTION_SECONDS:-180}" \
  --output "$OUT/perception.json" > "$OUT/perception.log" 2>&1 &
probe_pid=$!
touch "$PERCEPTION_READY_FILE"
flight_status=0
probe_status=0
wait "$flight_pid" || flight_status=$?
wait "$probe_pid" || probe_status=$?
printf 'flight=%s\nperception=%s\n' "$flight_status" "$probe_status" > "$OUT/status.txt"
[[ "$flight_status" == 0 && "$probe_status" == 0 ]] || exit 1
[[ -s "$OUT/perception.json" ]] || exit 1
echo "Both smoke probes passed; independent clock, registration and accuracy review still required."
