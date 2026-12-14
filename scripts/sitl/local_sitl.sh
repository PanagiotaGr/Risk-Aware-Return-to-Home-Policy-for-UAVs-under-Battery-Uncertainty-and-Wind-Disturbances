#!/usr/bin/env bash
# Local experimental SITL entry point. No physical vehicle support.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT_DIR"

usage() {
  cat <<'HELP'
Usage: bash scripts/sitl/local_sitl.sh check|setup|verify|gui [scenario]
  check   Check host and report installed tools without changing anything.
  setup   Install host dependencies and build the pinned ROS/PX4 workspace.
  verify  Run the strict headless recovery experiment and render real telemetry.
  gui     Start Gazebo and RViz2 with recording enabled (Ctrl-C to stop).
Requires Ubuntu 24.04 and ROS 2 Jazzy installed via the official instructions:
https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
HELP
}

case "${1:-}" in
  -h|--help|"") usage; exit 0 ;;
  check|setup|verify|gui) mode="$1" ;;
  *) usage >&2; exit 2 ;;
esac
scenario="${2:-high_risk}"
case "$scenario" in
  high_risk|nominal|headwind) ;;
  *) echo "Unknown scenario: $scenario" >&2; exit 2 ;;
esac
if (( $# > 2 )); then usage >&2; exit 2; fi

# Do not install system packages implicitly or attempt unsupported hosts.
source /etc/os-release
if [[ "${ID:-}" != ubuntu || "${VERSION_ID:-}" != 24.04 ]]; then
  echo "Unsupported host: ${PRETTY_NAME:-unknown}; Ubuntu 24.04 required." >&2
  exit 2
fi
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "ROS 2 Jazzy missing. Install it using the URL in --help." >&2
  exit 2
fi
if (( EUID == 0 )); then
  echo "Use a regular user with sudo access, not a root shell." >&2
  exit 2
fi
set +u
source /opt/ros/jazzy/setup.bash
set -u

if [[ "$mode" == check ]]; then
  missing=0
  for command in git python3 cmake make colcon rosdep ros2 gz rviz2; do
    if command -v "$command" >/dev/null; then
      printf '%s: %s\n' "$command" "$(command -v "$command")"
    else
      echo "$command: missing"
      missing=1
    fi
  done
  exit "$missing"
fi

export DEPS_DIR="${DEPS_DIR:-$ROOT_DIR/.deps}"
export PX4_DIR="${PX4_DIR:-$DEPS_DIR/PX4-Autopilot}"
export PX4_MSGS_DIR="${PX4_MSGS_DIR:-$DEPS_DIR/px4_msgs}"
export AGENT_DIR="${AGENT_DIR:-$DEPS_DIR/Micro-XRCE-DDS-Agent}"
if [[ "$mode" == setup ]]; then
  sudo apt-get update
  sudo apt-get install -y git build-essential cmake python3-pip \
    python3-colcon-common-extensions python3-rosdep python3-matplotlib \
    ros-jazzy-fastrtps ros-jazzy-fastcdr libspdlog-dev ros-jazzy-rviz2
  INSTALL_SYSTEM_DEPS=1 AGENT_USE_ROS_DDS="${AGENT_USE_ROS_DDS:-1}" \
    bash scripts/sitl/prepare_dependencies.sh
  if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
  fi
  rosdep update
  rosdep install --from-paths src "$PX4_MSGS_DIR" --ignore-src -y --rosdistro jazzy
  bash scripts/sitl/build_ros2.sh
  (cd "$PX4_DIR" && make px4_sitl_default)
  echo "Build complete. Run verify or gui for runtime validation."
  exit 0
fi

if [[ ! -f "$ROOT_DIR/install/setup.bash" || ! -d "$PX4_DIR" ||
      ! -x "${AGENT_BIN:-$AGENT_DIR/install/bin/MicroXRCEAgent}" ]]; then
  echo "Workspace/dependencies missing. Run setup first." >&2
  exit 2
fi
if [[ "$mode" == gui && -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
  echo "No graphical display detected. Use verify for a headless run." >&2
  exit 2
fi

mkdir -p "$ROOT_DIR/results/sitl/$scenario"
RESULT_DIR="$(mktemp -d "$ROOT_DIR/results/sitl/$scenario/local.XXXXXX")"
export RESULT_DIR
echo "Run directory: $RESULT_DIR"
git rev-parse HEAD > "$RESULT_DIR/revision.txt"
git status --porcelain > "$RESULT_DIR/worktree-status.txt"
for name in PX4_DIR PX4_MSGS_DIR AGENT_DIR; do
  revision="$(git -C "${!name}" rev-parse HEAD)"
  printf '%s %s\n' "$name" "$revision" >> "$RESULT_DIR/dependency-revisions.txt"
done

flight_status=0
if [[ "$mode" == verify ]]; then
  REQUIRE_HOME_DISARM=true bash scripts/sitl/verify_scenario.sh "$scenario" || flight_status=$?
else
  SITL_GUI=1 SITL_RVIZ=true bash scripts/sitl/run_scenario.sh "$scenario" || flight_status=$?
fi
printf '%s\n' "$flight_status" > "$RESULT_DIR/runner-exit-code.txt"
render_status=0
found=0
for directory in "$RESULT_DIR"/evidence.*; do
  if [[ -s "$directory/telemetry.jsonl" ]]; then
    found=1
    python3 scripts/sitl/render_flight_evidence.py "$directory" || render_status=$?
  fi
done
echo "Run evidence: $RESULT_DIR"
if [[ "$flight_status" != 0 ]]; then exit "$flight_status"; fi
if [[ "$render_status" != 0 ]]; then exit "$render_status"; fi
if [[ "$mode" == verify && "$found" == 0 ]]; then
  echo "Verifier returned success but no telemetry was recorded." >&2
  exit 1
fi
