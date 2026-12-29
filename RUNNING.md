# Running the UAV RTH research software

## Core dependency-light research path

Python 3.10 or newer:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e '.[dev]'
ruff check .
black --check .
pytest -q
```

A controlled core experiment can be run without ROS 2:

```bash
python scripts/run_experiment.py \
  --config configs/experiments/nominal.yaml \
  --output-dir results/verification/nominal
```

## Realistic PX4 simulation

```bash
scripts/px4/setup.sh
scripts/px4/fly.sh headwind_return gui:=true
```

See `docs/PX4_REALISTIC_SIMULATION.md`, which also covers Windows (WSL2).

## Native ROS 2 / Gazebo simulation (no PX4)

```bash
scripts/gazebo/build.sh
source install/setup.bash
ros2 launch uav_gazebo rth.launch.py scenario:=headwind_return gui:=true
```

See `docs/GAZEBO_SIMULATION.md` for installation, scenarios, policies and limitations.

## ROS 2 / PX4 / Gazebo SITL path

The integration is simulation-only and preserves the core `risk_rth` mathematical model.
It targets ROS 2 Jazzy, PX4 v1.17.0, matching `px4_msgs` v1.17.0, Micro XRCE-DDS Agent
v2.4.3, and PX4 Gazebo `gz_x500`.

Prepare pinned dependencies and system simulation packages:

```bash
INSTALL_SYSTEM_DEPS=1 scripts/sitl/prepare_dependencies.sh
```

Build and test:

```bash
scripts/sitl/build_ros2.sh
```

Run the deterministic recovery verification:

```bash
TIMEOUT_S=150 scripts/sitl/verify_scenario.sh high_risk
```

See `docs/ros2_px4_gazebo.md` for interfaces, assumptions, action mappings, scenarios,
validation criteria, and limitations.

A successful SITL run is integration evidence only. It is not real-flight validation and
does not establish a safety guarantee.
