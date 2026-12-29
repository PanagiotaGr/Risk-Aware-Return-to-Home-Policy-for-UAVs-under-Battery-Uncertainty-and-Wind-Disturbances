#!/usr/bin/env bash
# Build PX4 SITL, the DDS agent and this workspace for the realistic simulation.
# Run inside the environment of scripts/gazebo/environment.yml. No root needed.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DEPS="${DEPS_DIR:-$HOME/uav_rth_deps}"
JOBS="${JOBS:-$(nproc)}"
PX4_TAG=v1.17.0
AGENT_TAG=v2.4.3

for tool in ros2 gz colcon cmake ninja git python3; do
  command -v "$tool" >/dev/null || {
    echo "$tool not found. Activate the environment first: micromamba activate uav-rth" >&2
    exit 2
  }
done
mkdir -p "$DEPS"

echo "== 1/4 PX4 $PX4_TAG sources"
if [[ ! -d "$DEPS/PX4-Autopilot/.git" ]]; then
  git clone --depth 1 --branch "$PX4_TAG" https://github.com/PX4/PX4-Autopilot "$DEPS/PX4-Autopilot"
fi
cd "$DEPS/PX4-Autopilot"
git submodule init
# Only used on ModalAI hardware, and hosted outside GitHub.
git config submodule.boards/modalai/voxl2/libfc-sensor-api.update none
git submodule update --recursive --init --force

# Build settings only; no flight code changes. Current protobuf needs C++17, and the
# optical flow camera plugin (unused here) does not build with OpenCV 5.
sed -i 's/set(CMAKE_CXX_STANDARD 14)/set(CMAKE_CXX_STANDARD 17)/' CMakeLists.txt
grep -q "Wno-deprecated-declarations" CMakeLists.txt || sed -i \
  '/^set(CMAKE_CXX_STANDARD_REQUIRED ON)/a add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wno-deprecated-declarations>)' \
  CMakeLists.txt
sed -i '/add_subdirectory(optical_flow)/d; s/DEPENDS OpticalFlowSystem /DEPENDS /' \
  src/modules/simulation/gz_plugins/CMakeLists.txt

echo "== 2/4 PX4 build"
[[ -d "$DEPS/px4-python" ]] || python3 -m venv "$DEPS/px4-python"
# Without PYTHONPATH, or pip skips packages that only the ROS environment has.
env -u PYTHONPATH "$DEPS/px4-python/bin/python" -m pip install --quiet "empy==3.3.4" pyros-genmsg jinja2 kconfiglib \
  jsonschema future toml pyyaml numpy packaging setuptools
(
  unset PYTHONPATH
  export PATH="$DEPS/px4-python/bin:$PATH"
  cmake -S . -B build/px4_sitl_default -G Ninja -DCONFIG=px4_sitl_default \
    -DPython3_EXECUTABLE="$DEPS/px4-python/bin/python" \
    -DPYTHON_EXECUTABLE="$DEPS/px4-python/bin/python"
  ninja -C build/px4_sitl_default -j "$JOBS"
)

echo "== 3/4 Micro XRCE-DDS Agent $AGENT_TAG"
if [[ ! -d "$DEPS/agent/.git" ]]; then
  git clone --depth 1 --branch "$AGENT_TAG" https://github.com/eProsima/Micro-XRCE-DDS-Agent "$DEPS/agent"
fi
cmake -S "$DEPS/agent" -B "$DEPS/agent/build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DUAGENT_P2P_PROFILE=OFF
ninja -C "$DEPS/agent/build" -j "$JOBS"

echo "== 4/4 ROS 2 workspace"
if [[ ! -d "$DEPS/px4_msgs/.git" ]]; then
  git clone --depth 1 --branch "$PX4_TAG" https://github.com/PX4/px4_msgs "$DEPS/px4_msgs"
fi
cd "$ROOT"
colcon build --base-paths src "$DEPS/px4_msgs" --packages-up-to uav_bringup

echo "Ready. Fly with: scripts/px4/fly.sh headwind_return gui:=true"
