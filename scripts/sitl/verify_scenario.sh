#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SCENARIO="${1:-high_risk}"
EXPECTED_ACTION="${SITL_EXPECTED_ACTION:-RETURN_HOME_DIRECT}"
EXPECTED_PX4_MODE="${SITL_EXPECTED_PX4_MODE:-AUTO_RTL}"
DEPS_DIR="${DEPS_DIR:-$ROOT_DIR/.deps}"
PX4_DIR="${PX4_DIR:-$DEPS_DIR/PX4-Autopilot}"
AGENT_DIR="${AGENT_DIR:-$DEPS_DIR/Micro-XRCE-DDS-Agent}"
AGENT_BIN="${AGENT_BIN:-$AGENT_DIR/install/bin/MicroXRCEAgent}"
PX4_WORLD="${PX4_WORLD:-default}"
PX4_TARGET="${PX4_TARGET:-gz_x500}"
case "$PX4_TARGET" in gz_x500|gz_x500_depth) ;; *) echo "Unsupported PX4_TARGET" >&2; exit 2 ;; esac
RESULT_DIR="${RESULT_DIR:-$ROOT_DIR/results/sitl/$SCENARIO}"
TIMEOUT_S="${TIMEOUT_S:-300}"
if [[ "$TIMEOUT_S" =~ ^[0-9]+$ ]]; then TIMEOUT_S="${TIMEOUT_S}.0"; fi
REQUIRE_HOME_DISARM="${REQUIRE_HOME_DISARM:-true}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export LD_LIBRARY_PATH="$AGENT_DIR/install/lib:$AGENT_DIR/install/lib64:${LD_LIBRARY_PATH:-}"

if [[ ! -x "$AGENT_BIN" ]]; then
  echo "MicroXRCEAgent not found: $AGENT_BIN" >&2
  exit 2
fi
if [[ ! -d "$PX4_DIR" ]]; then
  echo "PX4_DIR does not exist: $PX4_DIR" >&2
  exit 2
fi
if [[ ! -f "$ROOT_DIR/install/setup.bash" ]]; then
  echo "ROS workspace is not built. Run scripts/sitl/build_ros2.sh." >&2
  exit 2
fi

mkdir -p "$RESULT_DIR"
EVIDENCE_DIR="$(mktemp -d "$RESULT_DIR/evidence.XXXXXX")"
git -C "$ROOT_DIR" rev-parse HEAD > "$EVIDENCE_DIR/revision.txt"
printf "target=%s\nworld=%s\n" "$PX4_TARGET" "$PX4_WORLD" > "$EVIDENCE_DIR/gazebo-model.txt"
cp "$ROOT_DIR/src/uav_bringup/config/${SCENARIO}.yaml" "$EVIDENCE_DIR/scenario.yaml"
# ROS-generated setup scripts may read unset environment variables.
set +u
source /opt/ros/jazzy/setup.bash
set -u
set +u
source "$ROOT_DIR/install/setup.bash"
set -u

CONFIG="$(ros2 pkg prefix --share uav_bringup)/config/${SCENARIO}.yaml"
if [[ ! -f "$CONFIG" ]]; then
  echo "Unknown scenario config: $CONFIG" >&2
  exit 2
fi

cleanup() {
  jobs -pr | xargs -r kill || true
}
trap cleanup EXIT INT TERM

echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" | tee "$RESULT_DIR/environment.log"
"$AGENT_BIN" udp4 -p 8888 >"$RESULT_DIR/microxrce.log" 2>&1 &
if [[ "${GITHUB_ACTIONS:-}" == true ]]; then
  python3 "$ROOT_DIR/scripts/sitl/ci_gcs.py" > "$RESULT_DIR/gcs.log" 2>&1 &
fi
(
  cd "$PX4_DIR"
  if [[ "${GITHUB_ACTIONS:-}" == true ]]; then
    export PX4_DIR
    if [[ "${SITL_GUI:-0}" == "1" ]]; then
      exec env -u HEADLESS bash "$ROOT_DIR/scripts/sitl/ci_px4_daemon.sh" "$PX4_TARGET" "$PX4_WORLD"
    else
      exec env HEADLESS=1 bash "$ROOT_DIR/scripts/sitl/ci_px4_daemon.sh" "$PX4_TARGET" "$PX4_WORLD"
    fi
  fi
  if [[ "${SITL_GUI:-0}" == "1" ]]; then
    env -u HEADLESS PX4_GZ_WORLD="$PX4_WORLD" make px4_sitl "$PX4_TARGET"
  else
    HEADLESS=1 PX4_GZ_WORLD="$PX4_WORLD" make px4_sitl "$PX4_TARGET"
  fi
) >"$RESULT_DIR/px4_gazebo.log" 2>&1 &

sleep 8

# Optional perception readiness gate for the combined experiment.
if [[ -n "${PERCEPTION_READY_FILE:-}" ]]; then
  for ((attempt=0; attempt<120; attempt++)); do
    [[ -f "$PERCEPTION_READY_FILE" ]] && break
    sleep 1
  done
  [[ -f "$PERCEPTION_READY_FILE" ]] || { echo "Perception did not become ready" >&2; exit 2; }
fi

# Start the observer before the scenario, so early transitions are not missed.
READY_FILE="$EVIDENCE_DIR/probe.ready"
ros2 run uav_px4 sitl_probe --ros-args \
  -p timeout_s:="$TIMEOUT_S" \
  -p expected_action:="$EXPECTED_ACTION" \
  -p expected_px4_mode:="$EXPECTED_PX4_MODE" \
  -p require_home_disarm:="$REQUIRE_HOME_DISARM" \
  -p ready_file:="$READY_FILE" >"$RESULT_DIR/probe.log" 2>&1 &
probe_pid=$!

# A ready marker confirms subscription construction, not DDS discovery.
for ((attempt=0; attempt<100; attempt++)); do
  if [[ -f "$READY_FILE" ]]; then break; fi
  if ! kill -0 "$probe_pid" 2>/dev/null; then break; fi
  sleep 0.1
done
if [[ ! -f "$READY_FILE" ]] || ! kill -0 "$probe_pid" 2>/dev/null; then
  echo "SITL probe failed to initialize before scenario launch." >&2
  cat "$RESULT_DIR/probe.log" >&2
  exit 2
fi

ros2 launch uav_bringup px4_risk_sitl.launch.py \
  config:="$CONFIG" start_agent:=false start_scenario:=true \
  execute_commands:=true record_evidence:=true evidence_dir:="$EVIDENCE_DIR" \
  rviz:="${SITL_RVIZ:-false}" \
  >"$RESULT_DIR/ros2.log" 2>&1 &

probe_status=0
wait "$probe_pid" || probe_status=$?
cat "$RESULT_DIR/probe.log"
python3 "$ROOT_DIR/scripts/sitl/print_diagnostics.py" "$RESULT_DIR" || true
exit "$probe_status"
