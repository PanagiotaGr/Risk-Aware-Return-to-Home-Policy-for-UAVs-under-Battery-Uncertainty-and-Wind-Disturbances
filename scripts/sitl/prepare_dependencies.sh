#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DEPS_DIR="${DEPS_DIR:-$ROOT_DIR/.deps}"
PX4_DIR="${PX4_DIR:-$DEPS_DIR/PX4-Autopilot}"
PX4_MSGS_DIR="${PX4_MSGS_DIR:-$DEPS_DIR/px4_msgs}"
AGENT_DIR="${AGENT_DIR:-$DEPS_DIR/Micro-XRCE-DDS-Agent}"

PX4_TAG="${PX4_TAG:-v1.17.0}"
PX4_MSGS_TAG="${PX4_MSGS_TAG:-v1.17.0}"
AGENT_TAG="${AGENT_TAG:-v2.4.3}"

mkdir -p "$DEPS_DIR"

clone_tag() {
  local url="$1"
  local tag="$2"
  local destination="$3"
  shift 3
  if [[ -d "$destination/.git" ]]; then
    echo "Using existing dependency: $destination"
    return
  fi
  git clone --depth 1 --branch "$tag" "$@" "$url" "$destination"
}

clone_tag https://github.com/PX4/PX4-Autopilot.git "$PX4_TAG" "$PX4_DIR" --recursive
clone_tag https://github.com/PX4/px4_msgs.git "$PX4_MSGS_TAG" "$PX4_MSGS_DIR"
clone_tag https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$AGENT_TAG" "$AGENT_DIR"

if [[ "${INSTALL_SYSTEM_DEPS:-0}" == "1" ]]; then
  bash "$PX4_DIR/Tools/setup/ubuntu.sh" --no-nuttx
fi

cmake   -S "$AGENT_DIR"   -B "$AGENT_DIR/build"   -DCMAKE_BUILD_TYPE=Release   -DCMAKE_INSTALL_PREFIX="$AGENT_DIR/install"
cmake --build "$AGENT_DIR/build" --parallel
cmake --install "$AGENT_DIR/build"

echo
echo "Pinned dependencies prepared:"
echo "  PX4:        $PX4_TAG at $PX4_DIR"
echo "  px4_msgs:   $PX4_MSGS_TAG at $PX4_MSGS_DIR"
echo "  XRCE Agent: $AGENT_TAG at $AGENT_DIR/install/bin/MicroXRCEAgent"
echo "  DDS domain: ROS_DOMAIN_ID=0 by default in run/verify scripts"
