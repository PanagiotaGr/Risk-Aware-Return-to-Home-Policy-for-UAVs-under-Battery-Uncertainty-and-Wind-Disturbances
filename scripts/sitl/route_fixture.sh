#!/usr/bin/env bash
# Isolated GitHub-only physical SITL execution fixture; not a SLAM flight.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
[[ "${GITHUB_ACTIONS:-}" == true ]] || { echo "GitHub runner only"; exit 2; }
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PX4_UXRCE_DDS_NS=uav_route_sitl
export GZ_PARTITION="route_fixture_${GITHUB_RUN_ID:-$$}"
DEPS_DIR="${DEPS_DIR:-$ROOT/.deps}"
PX4_DIR="${PX4_DIR:-$DEPS_DIR/PX4-Autopilot}"
AGENT_DIR="${AGENT_DIR:-$DEPS_DIR/Micro-XRCE-DDS-Agent}"
AGENT_BIN="${AGENT_BIN:-$AGENT_DIR/install/bin/MicroXRCEAgent}"
export LD_LIBRARY_PATH="$AGENT_DIR/install/lib:$AGENT_DIR/install/lib64:${LD_LIBRARY_PATH:-}"
OUT="$ROOT/results/route-sitl-fixture"
mkdir -p "$OUT"
git rev-parse HEAD > "$OUT/revision.txt"
cleanup() {
  for pid in ${bag_pid:-} ${route_pid:-} ${fixture_pid:-} ${adapter_pid:-} ${px4_pid:-} ${agent_pid:-} ${gcs_pid:-}; do
    kill -INT "$pid" 2>/dev/null || true
  done
  for attempt in $(seq 1 10); do
    alive=0
    for pid in ${bag_pid:-} ${route_pid:-} ${fixture_pid:-} ${adapter_pid:-} ${px4_pid:-} ${agent_pid:-} ${gcs_pid:-}; do
      if kill -0 "$pid" 2>/dev/null; then alive=1; fi
    done
    [[ "$alive" == 0 ]] && break
    sleep 1
  done
  for pid in ${bag_pid:-} ${route_pid:-} ${fixture_pid:-} ${adapter_pid:-} ${px4_pid:-} ${agent_pid:-} ${gcs_pid:-}; do
    kill -TERM "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT
"$AGENT_BIN" udp4 -p 8888 > "$OUT/agent.log" 2>&1 &
agent_pid=$!
python3 scripts/sitl/ci_gcs.py > "$OUT/gcs.log" 2>&1 &
gcs_pid=$!
export PX4_DIR
HEADLESS=1 bash scripts/sitl/ci_px4_daemon.sh gz_x500 default > "$OUT/px4.log" 2>&1 &
px4_pid=$!
ros2 run uav_px4 telemetry_adapter --ros-args \
  -r /fmu/out/vehicle_local_position_v1:=/uav_route_sitl/fmu/out/vehicle_local_position_v1 \
  -r /fmu/out/vehicle_status_v1:=/uav_route_sitl/fmu/out/vehicle_status_v1 \
  -r /fmu/out/battery_status_v1:=/uav_route_sitl/fmu/out/battery_status_v1 \
  -r /fmu/out/wind:=/uav_route_sitl/fmu/out/wind > "$OUT/adapter.log" 2>&1 &
adapter_pid=$!
ros2 bag record -o "$OUT/bag" /uav_route_sitl/fmu/out/vehicle_local_position_v1 \
  /uav_route_sitl/fmu/out/vehicle_status_v1 /uav_route_sitl/fmu/in/trajectory_setpoint \
  /uav_route_sitl/fmu/out/vehicle_command_ack /uav_route_sitl/fmu/out/failsafe_flags \
  /uav_route_sitl/fmu/out/battery_status_v1 \
  /uav/mapping/known_free /uav/mapping/risk_route /uav/mapping/risk_route_status \
  /uav/battery /uav/wind /uav/mission_supervisor/decision > "$OUT/bag.log" 2>&1 &
bag_pid=$!
ros2 run uav_px4 route_sitl_fixture --ros-args -p evidence_dir:="$OUT" > "$OUT/fixture.log" 2>&1 &
fixture_pid=$!
for attempt in $(seq 1 90); do
  [[ -s "$OUT/fixture-route.yaml" ]] && break
  kill -0 "$fixture_pid" "$px4_pid" || exit 1
  sleep 1
done
[[ -s "$OUT/fixture-route.yaml" ]] || { echo "No PX4 reference origin"; exit 1; }
ros2 run uav_px4 risk_route_sitl --ros-args --params-file "$OUT/fixture-route.yaml" > "$OUT/route.log" 2>&1 &
route_pid=$!
status=0
wait "$fixture_pid" || status=$?
cat "$OUT/fixture-result.json"
[[ "$status" == 0 ]]
python3 - "$OUT/fixture-result.json" <<'PY'
import json
import sys
with open(sys.argv[1]) as file:
    report = json.load(file)
assert report["passed"] is True
PY
