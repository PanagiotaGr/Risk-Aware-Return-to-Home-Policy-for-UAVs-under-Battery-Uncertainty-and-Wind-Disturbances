# ROS 2 / PX4 / Gazebo SITL integration

## Scope and evidence boundary

This integration connects the repository's existing risk-aware research architecture to
ROS 2 and PX4 Software-In-The-Loop (SITL) running in Gazebo. It is intentionally
simulation-only. It does not provide hardware-in-the-loop evidence, real-flight evidence,
a calibrated aircraft energy model, certification, or a formal safety guarantee.

The integration must not be interpreted as changing the mathematical risk model. The ROS
planner is an adapter: it converts telemetry to the existing model objects and calls
`RiskAwareMissionSupervisor.decide(...)`. The battery, wind, energy, Monte Carlo,
destination-selection, and sequential-policy equations remain in `risk_rth/`.

## Pinned software stack

The reproducible path pins:

- Ubuntu 24.04;
- ROS 2 Jazzy;
- PX4 Autopilot `v1.17.0`;
- `px4_msgs` `v1.17.0`;
- Micro XRCE-DDS Agent `v2.4.3`;
- PX4 SITL with the Gazebo `gz_x500` target.

PX4 and `px4_msgs` are pinned to the same release to avoid DDS message-definition drift.

## Data path

```text
Gazebo gz_x500
    |
    v
PX4 SITL
    |
    | uXRCE-DDS
    v
/fmu/out/*
    |
    v
uav_px4/telemetry_adapter
    |
    +--> /uav/state
    +--> /uav/battery
    +--> /uav/wind
             |
             v
       uav_planner
             |
             | calls existing risk_rth supervisor
             v
/uav/mission_supervisor/decision
             |
             v
uav_px4/mission_executor
             |
             v
/fmu/in/vehicle_command
```

## ROS 2 interfaces

### Adapted vehicle state

`/uav/state` uses `uav_interfaces/msg/UavState`.

The integration research frame is:

- `x`: north, metres;
- `y`: east, metres;
- `z`: up, metres;
- origin: the first valid PX4 `VehicleLocalPosition` sample.

PX4 local position is NED, so horizontal axes are retained and the down axis is negated.
This is an integration convention, not a change to the risk model.

`mission_progress` is clamped to `[0, 1]`. The deterministic straight-line scenarios
use horizontal distance from the integration home origin divided by the configured target
distance. This matches the progress convention used by the repository's straight-line
closed-loop simulator for the outbound leg.

### Adapted battery state

`/uav/battery` uses PX4 `BatteryStatus.remaining` as the observed SoC. The uncertainty
fed to `BatteryModel.soc_noise_std` remains an explicit scenario parameter. PX4 battery
telemetry is not treated as an identified electrochemical model.

### Adapted wind state

`/uav/wind` uses PX4 EKF wind when `/fmu/out/wind` is available. The horizontal
north/east vector is passed to the existing `WindModel`. If PX4 does not publish a usable
wind estimate within the configured stale interval, a deterministic configured fallback
wind is published. The fallback is always labeled `configured_fallback`.

This distinction matters: a configured fallback wind is a controlled experiment input,
not an observed Gazebo/PX4 wind estimate.

### Mission supervisor decision

`/uav/mission_supervisor/decision` exposes:

- selected action;
- safe-completion and safe-return probabilities;
- configured safe-return threshold;
- feasibility flag;
- destination, when the core supervisor returns one;
- expected and residual energy terms;
- action score;
- Monte Carlo sample count and deterministic decision index.

The legacy `/uav/rth_decision` topic remains available for compatibility. Its
`trigger_rth` field is true only for `RETURN_HOME_DIRECT`; alternate or emergency
actions are not falsely represented as a direct RTH.

## PX4 action execution boundary

Only actions with an unambiguous integration mapping are executed:

| Supervisor action | PX4 SITL execution |
|---|---|
| `RETURN_HOME_DIRECT` | `VEHICLE_CMD_NAV_RETURN_TO_LAUNCH` |
| `EMERGENCY_LAND` | `VEHICLE_CMD_NAV_LAND` |
| `ABORT_MISSION` | `VEHICLE_CMD_NAV_LAND` |
| `LAND_AT_ALTERNATE_SITE` | Decision is published; execution not implemented |
| `HOLD_POSITION` | Decision is published; execution not implemented |
| `REDUCE_SPEED` | Decision is published; execution not implemented |
| wind-/route-specific actions | Decision is published; execution not implemented |

Unsupported actions are reported on `/uav/mission_executor/status`; they are never
silently converted to RTL or another maneuver. Alternate-site execution is deliberately
left incomplete because the core supervisor returns local XY while native PX4 land
commands require an appropriate executable destination representation. Adding a fake
mapping would alter the intended research action semantics.

The executor rejects command execution when `simulation_only=false`.

## Deterministic scenarios

Three configuration files are installed with `uav_bringup`:

- `nominal.yaml`: short, high-energy outbound leg; command execution disabled by default;
- `high_risk.yaml`: long outbound leg with a deliberately stressed research energy
  configuration intended to cross the existing safe-return constraint and exercise PX4 RTL;
- `headwind.yaml`: deterministic positive-north wind fallback with a stressed energy
  configuration. For physical Gazebo wind studies, run it with a suitable Gazebo world
  and keep the fallback/observed-wind provenance in the recorded logs.

Scenario values are research stress-test parameters. They are not calibrated parameters
for the Gazebo x500 vehicle and do not make the core probability estimate physically
calibrated.

The offboard driver publishes position-control heartbeats and a fixed outbound position
setpoint at 10 Hz, warms up the PX4 offboard stream before requesting offboard/arm, and
yields when the supervisor emits a recovery action.

## Reproducible commands

Prepare exact external dependency versions:

```bash
INSTALL_SYSTEM_DEPS=1 scripts/sitl/prepare_dependencies.sh
```

Build the ROS 2 workspace and run package tests:

```bash
scripts/sitl/build_ros2.sh
```

Run the deterministic high-risk scenario interactively:

```bash
scripts/sitl/run_scenario.sh high_risk
```

Run the automated end-to-end verification:

```bash
TIMEOUT_S=150 scripts/sitl/verify_scenario.sh high_risk
```

For the headwind configuration with PX4's Gazebo windy world:

```bash
PX4_WORLD=windy scripts/sitl/run_scenario.sh headwind
```

Logs are written under `results/sitl/<scenario>/`.

## Automated validation

The `ros2-px4-sitl-ci` workflow contains two stages.

### Stage 1: ROS 2 build/test

It builds matching `px4_msgs` and the integration packages with ROS 2 Jazzy, runs
`colcon test`, displays the generated mission-supervisor interface, and asks ROS launch
to parse/show the integration launch arguments.

### Stage 2: headless PX4 + Gazebo SITL

It prepares the pinned PX4 and XRCE-DDS dependencies, builds the ROS 2 workspace, starts
the DDS Agent and headless `gz_x500` SITL, launches the deterministic `high_risk`
scenario, and runs `sitl_probe`.

The probe passes only after all three are observed:

1. adapted PX4 vehicle state on `/uav/state`;
2. `RETURN_HOME_DIRECT` from the repository's mission supervisor;
3. PX4 `VehicleStatus` entering `AUTO_RTL`.

SITL logs are uploaded as CI artifacts even when this stage fails.

## Assumptions

1. The first valid PX4 local-position sample represents the scenario home origin.
2. The deterministic scenario is a straight outbound leg, so radial distance is a valid
   outbound mission-progress proxy.
3. PX4 and `px4_msgs` use matching v1.17.0 message definitions.
4. The integration uses one PX4 vehicle with system/component IDs set to 1.
5. The core battery capacity, health, reserve, energy coefficients, risk threshold, and
   wind uncertainty are research configuration inputs, not values identified for x500.
6. ROS wall/steady execution time is used for decision-time evolution; Gazebo lock-step
   time is not currently bridged into the research node.
7. When PX4 wind estimation is unavailable, configured fallback wind is an experiment
   input rather than telemetry evidence.

## Known validation limits

- No physical vehicle is used.
- No hardware-in-the-loop test is claimed.
- No real-flight validation is claimed.
- No platform identification/calibration is claimed.
- No formal or regulatory safety guarantee is claimed.
- Alternate-site, hold, reduced-speed, and wind-aware route actions do not yet have
  validated PX4 execution mappings.
- A passing deterministic SITL run validates software/data-flow integration for that
  configuration; it does not validate real-world probability calibration or safety.

## External references

- PX4 ROS 2 user guide: https://docs.px4.io/main/en/ros2/user_guide
- PX4 ROS 2 message translation: https://docs.px4.io/main/en/ros2/px4_ros2_msg_translation_node
- PX4 Gazebo simulation: https://docs.px4.io/main/en/sim_gazebo_gz/
- ROS 2 Jazzy installation: https://docs.ros.org/en/jazzy/Installation.html
