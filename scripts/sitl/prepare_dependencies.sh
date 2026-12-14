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

# Prefer the compatible Jazzy-provided DDS libraries in CI. The standalone
# source build remains available for local users.
if [[ "${AGENT_USE_ROS_DDS:-0}" == "1" ]]; then
  (
    set +u
    source /opt/ros/jazzy/setup.bash
    set -u
    # Fail early rather than silently rebuilding the DDS stack on a constrained runner.
    for pkg in fastrtps fastcdr; do
      dpkg-query -W -f='${Status}\n' "ros-jazzy-$pkg" | grep -qx "install ok installed" || {
        echo "Install ros-jazzy-$pkg before building with AGENT_USE_ROS_DDS=1" >&2; exit 2;
      }
    done
    # Agent v2.4.3 expects spdlog v1.9.2 and its bundled fmt.
    # Ubuntu system fmt v9 rejects the Agent endpoint stream-formatting types.
    SPDLOG_DIR="$DEPS_DIR/spdlog-1.9.2"
    SPDLOG_PREFIX="$AGENT_DIR/install-spdlog"
    clone_tag https://github.com/gabime/spdlog.git v1.9.2 "$SPDLOG_DIR"
    [[ "$(git -C "$SPDLOG_DIR" rev-parse HEAD)" == eb3220622e73a4889eee355ffa37972b3cac3df5 ]] || {
      echo "Unexpected spdlog source revision" >&2; exit 2;
    }
    cmake -S "$SPDLOG_DIR" -B "$SPDLOG_DIR/build" \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$SPDLOG_PREFIX" \
      -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DSPDLOG_BUILD_SHARED=OFF \
      -DBUILD_SHARED_LIBS=OFF -DSPDLOG_FMT_EXTERNAL=OFF -DSPDLOG_FMT_EXTERNAL_HO=OFF \
      -DSPDLOG_BUILD_EXAMPLE=OFF -DSPDLOG_BUILD_TESTS=OFF -DSPDLOG_BUILD_BENCH=OFF \
      -DSPDLOG_INSTALL=ON
    cmake --build "$SPDLOG_DIR/build" --parallel "${AGENT_BUILD_JOBS:-2}"
    cmake --install "$SPDLOG_DIR/build"
    SPDLOG_CONFIG="$(find "$SPDLOG_PREFIX" -name spdlogConfig.cmake -print -quit)"
    [[ -n "$SPDLOG_CONFIG" ]] || { echo "Pinned spdlog config missing" >&2; exit 2; }
    cmake -S "$AGENT_DIR" -B "$AGENT_DIR/build-ros-dds" \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX="$AGENT_DIR/install" \
      -DUAGENT_SUPERBUILD=OFF \
      -DUAGENT_USE_SYSTEM_LOGGER=OFF \
      -DUAGENT_LOGGER_PROFILE=ON \
      -Dspdlog_DIR="$(dirname "$SPDLOG_CONFIG")" \
      -DUAGENT_USE_SYSTEM_FASTDDS=ON \
      -DUAGENT_USE_SYSTEM_FASTCDR=ON \
      -DUAGENT_BUILD_TESTS=OFF \
      -DUAGENT_P2P_PROFILE=OFF
    cmake --build "$AGENT_DIR/build-ros-dds" --parallel "${AGENT_BUILD_JOBS:-2}"
    cmake --install "$AGENT_DIR/build-ros-dds"
    export LD_LIBRARY_PATH="$AGENT_DIR/install/lib:$AGENT_DIR/install/lib64:${LD_LIBRARY_PATH:-}"
    ldd "$AGENT_DIR/install/bin/MicroXRCEAgent" | tee "$AGENT_DIR/agent-linkage.log"
    if grep -q 'not found' "$AGENT_DIR/agent-linkage.log"; then
      echo "Agent has unresolved shared libraries" >&2
      exit 1
    fi
    bash "$ROOT_DIR/scripts/sitl/check_agent_help.sh" \
      "$AGENT_DIR/install/bin/MicroXRCEAgent" "$AGENT_DIR/agent-help.log"
  )
else
  cmake -S "$AGENT_DIR" -B "$AGENT_DIR/build" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$AGENT_DIR/install"
  cmake --build "$AGENT_DIR/build" --parallel "${AGENT_BUILD_JOBS:-2}"
  cmake --install "$AGENT_DIR/build"
fi

echo
echo "Pinned dependencies prepared:"
echo "  PX4:        $PX4_TAG at $PX4_DIR"
echo "  px4_msgs:   $PX4_MSGS_TAG at $PX4_MSGS_DIR"
echo "  XRCE Agent: $AGENT_TAG at $AGENT_DIR/install/bin/MicroXRCEAgent"
echo "  DDS domain: ROS_DOMAIN_ID=0 by default in run/verify scripts"
