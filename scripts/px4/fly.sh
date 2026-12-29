#!/usr/bin/env bash
# Fly one PX4 scenario: scripts/px4/fly.sh [scenario] [launch arguments...]
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DEPS="${DEPS_DIR:-$HOME/uav_rth_deps}"
cd "$ROOT"
if [[ ! -f install/setup.bash || ! -x "$DEPS/PX4-Autopilot/build/px4_sitl_default/bin/px4" ]]; then
  echo "Not built yet. Run scripts/px4/setup.sh first." >&2
  exit 2
fi
source install/setup.bash
scenario="${1:-headwind_return}"
shift || true
exec ros2 launch uav_bringup px4_rth.launch.py scenario:="$scenario" \
  px4_dir:="$DEPS/PX4-Autopilot" agent:="$DEPS/agent/build/MicroXRCEAgent" "$@"
