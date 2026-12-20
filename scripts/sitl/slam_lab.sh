#!/usr/bin/env bash
# Independent real sensor/SLAM experiment, not aircraft flight.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
export GZ_PARTITION="slam_lab_${GITHUB_RUN_ID:-$$}"
export LIBGL_ALWAYS_SOFTWARE=1
export ROS_HOME="$(mktemp -d)"
OUT="${RESULT_DIR:-$ROOT/results/slam/lab}"
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
if [[ -e "$OUT/probe.ready" || -e "$OUT/map.db" || -e "$OUT/revision.txt" ]]; then
  echo "Use a fresh SLAM evidence directory" >&2
  exit 2
fi
git rev-parse HEAD > "$OUT/revision.txt"
cleanup() {
  for pid in ${bag_pid:-} ${probe_pid:-} ${launch_pid:-} ${gz_pid:-}; do
    kill -INT "$pid" 2>/dev/null || true
  done
  # Give rosbag and RTAB-Map time to flush their databases.
  for attempt in $(seq 1 10); do
    alive=0
    for pid in ${bag_pid:-} ${probe_pid:-} ${launch_pid:-} ${gz_pid:-}; do
      if kill -0 "$pid" 2>/dev/null; then alive=1; fi
    done
    [[ "$alive" == 0 ]] && break
    sleep 1
  done
  for pid in ${bag_pid:-} ${probe_pid:-} ${launch_pid:-} ${gz_pid:-}; do
    kill -TERM "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
  for file in gazebo.log slam.log bag.log readiness.log probe.log motion.log; do
    if [[ -f "$OUT/$file" ]]; then
      echo "--- $file ---"
      tail -n 120 "$OUT/$file" || true
    fi
  done
  rm -rf "$ROS_HOME"
}
trap cleanup EXIT
if [[ "${SLAM_GUI:-0}" == 1 ]]; then
  gz sim -r "$ROOT/sim/worlds/slam_lab.sdf" > "$OUT/gazebo.log" 2>&1 &
else
  gz sim -s -r --headless-rendering "$ROOT/sim/worlds/slam_lab.sdf" > "$OUT/gazebo.log" 2>&1 &
fi
gz_pid=$!
ready=0
for attempt in $(seq 1 90); do
  gz topic -l > "$OUT/topics.txt" || true
  if grep -Fxq /lab/rgbd/image "$OUT/topics.txt" &&
     grep -Fxq /lab/rgbd/depth_image "$OUT/topics.txt" &&
     grep -Fxq /lab/rgbd/camera_info "$OUT/topics.txt" &&
     { grep -Fxq /clock "$OUT/topics.txt" || grep -Fxq /world/slam_lab/clock "$OUT/topics.txt"; }; then ready=1; break; fi
  kill -0 "$gz_pid" || exit 1
  sleep 1
done
[[ "$ready" == 1 ]] || { cat "$OUT/topics.txt"; exit 1; }
# One RGBD sensor with shared pixel geometry in this fixture only.
CLOCK=/clock
if ! grep -Fxq /clock "$OUT/topics.txt"; then CLOCK=/world/slam_lab/clock; fi
ros2 launch "$ROOT/src/uav_bringup/launch/rgbd_slam.launch.py" \
  gz_rgb:=/lab/rgbd/image gz_depth:=/lab/rgbd/depth_image \
  gz_info:=/lab/rgbd/camera_info gz_clock:="$CLOCK" \
  registered_rgbd:=true database_path:="$OUT/map.db" rviz:="${SLAM_RVIZ:-false}" > "$OUT/slam.log" 2>&1 &
launch_pid=$!
ros2 bag record -o "$OUT/slam_bag" /clock /tf /tf_static \
  /uav/slam/odom /uav/slam/odom_info /uav/slam/cloud_map \
  /uav/slam/rgb/camera_info > "$OUT/bag.log" 2>&1 &
bag_pid=$!
for topic in /uav/slam/rgb/image /uav/slam/depth/image /uav/slam/rgb/camera_info; do
  timeout 20 ros2 topic echo --once --qos-reliability best_effort "$topic" --field header >> "$OUT/readiness.log" 2>&1
done
python3 scripts/sitl/slam_probe.py --seconds 90 --ready-file "$OUT/probe.ready" --output "$OUT/probe.json" > "$OUT/probe.log" 2>&1 &
probe_pid=$!
for attempt in $(seq 1 30); do
  [[ -f "$OUT/probe.ready" ]] && break
  kill -0 "$probe_pid" || exit 1
  sleep 1
done
[[ -f "$OUT/probe.ready" ]] || { echo "SLAM odometry never initialized" >&2; exit 1; }
# Deterministic movement of an isolated laboratory camera, not an aircraft controller.
for step in $(seq 1 20); do
  x="$(awk -v i="$step" 'BEGIN {printf "%.3f", i*0.04}')"
  y="$(awk -v i="$step" 'BEGIN {printf "%.3f", i*0.025}')"
  response="$(gz service -s /world/slam_lab/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 2000 \
    --req "name: 'rgbd_rig', position: {x: $x, y: $y, z: 1.2}, orientation: {w: 1}" \
    2>&1)"
  printf 'step=%s\n%s\n' "$step" "$response" >> "$OUT/motion.log"
  grep -Eq "data: true" <<< "$response" || { echo "Pose update failed at step $step" >&2; exit 1; }
  sleep 0.8
done
wait "$probe_pid"
cat "$OUT/probe.json"
