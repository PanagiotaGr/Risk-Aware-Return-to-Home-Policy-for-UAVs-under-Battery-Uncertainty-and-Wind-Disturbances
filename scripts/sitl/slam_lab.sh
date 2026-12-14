#!/usr/bin/env bash
# Independent real sensor/SLAM experiment, not aircraft flight.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
export GZ_PARTITION="slam_lab_${GITHUB_RUN_ID:-$$}"
export LIBGL_ALWAYS_SOFTWARE=1
OUT="${RESULT_DIR:-$ROOT/results/slam/lab}"
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
git rev-parse HEAD > "$OUT/revision.txt"
cleanup() {
  for pid in ${probe_pid:-} ${launch_pid:-} ${gz_pid:-}; do
    kill -INT "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT
gz sim -s -r --headless-rendering "$ROOT/sim/worlds/slam_lab.sdf" > "$OUT/gazebo.log" 2>&1 &
gz_pid=$!
ready=0
for attempt in $(seq 1 90); do
  gz topic -l > "$OUT/topics.txt" || true
  if grep -Fxq /lab/rgbd/image "$OUT/topics.txt" &&
     grep -Fxq /lab/rgbd/depth_image "$OUT/topics.txt" &&
     grep -Fxq /lab/rgbd/camera_info "$OUT/topics.txt" &&
     grep -Fxq /clock "$OUT/topics.txt"; then ready=1; break; fi
  kill -0 "$gz_pid" || exit 1
  sleep 1
done
[[ "$ready" == 1 ]] || { cat "$OUT/topics.txt"; exit 1; }
# One RGBD sensor with shared pixel geometry in this fixture only.
ros2 launch "$ROOT/src/uav_bringup/launch/rgbd_slam.launch.py" \
  gz_rgb:=/lab/rgbd/image gz_depth:=/lab/rgbd/depth_image \
  gz_info:=/lab/rgbd/camera_info gz_clock:=/clock \
  registered_rgbd:=true database_path:="$OUT/map.db" > "$OUT/slam.log" 2>&1 &
launch_pid=$!
python3 scripts/sitl/slam_probe.py --output "$OUT/probe.json" > "$OUT/probe.log" 2>&1 &
probe_pid=$!
sleep 8
# Deterministic movement of an isolated laboratory camera, not an aircraft controller.
for step in $(seq 1 20); do
  x="$(awk -v i="$step" 'BEGIN {printf "%.3f", i*0.04}')"
  y="$(awk -v i="$step" 'BEGIN {printf "%.3f", i*0.025}')"
  gz service -s /world/slam_lab/set_pose --reqtype gz.msgs.Pose \
    --reptype gz.msgs.Boolean --timeout 2000 \
    --req "name: 'rgbd_rig', position: {x: $x, y: $y, z: 1.2}, orientation: {w: 1}" \
    >> "$OUT/motion.log"
  sleep 0.8
done
wait "$probe_pid"
cat "$OUT/probe.json"
