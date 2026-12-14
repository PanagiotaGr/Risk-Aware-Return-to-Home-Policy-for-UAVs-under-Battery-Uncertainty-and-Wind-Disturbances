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
  configuration. The outbound target is north of home, so the RTH direction is south and
  positive-north wind is a headwind under the unchanged core energy-model sign convention.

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

Use `ROS_DOMAIN_ID=0` by default so ROS 2 and the PX4 uXRCE-DDS client share the
standard SITL DDS domain. Override it only if PX4 is configured for the same nonzero
domain. The run and verification scripts also expose the locally installed XRCE-Agent
libraries through `LD_LIBRARY_PATH`.

Logs are written under `results/sitl/<scenario>/`.

## Automated validation

The `ros2-px4-sitl-ci` workflow contains two stages.

### Stage 1: ROS 2 build/test

It builds matching `px4_msgs` and the integration packages with ROS 2 Jazzy, runs
`colcon test`, displays the generated mission-supervisor interface, and asks ROS launch
to parse/show the integration launch arguments.

### Stage 2: headless PX4 + Gazebo SITL

It prepares the pinned PX4 and XRCE-DDS dependencies, prebuilds PX4 SITL firmware, builds
the ROS 2 workspace, starts the DDS Agent and headless `gz_x500` SITL, launches the
deterministic `high_risk` scenario, and runs `sitl_probe`.

The probe passes only after all three are observed:

1. adapted PX4 vehicle state on `/uav/state`;
2. `RETURN_HOME_DIRECT` from the repository's mission supervisor;
3. PX4 `VehicleStatus` entering `AUTO_RTL`.

SITL logs are uploaded as CI artifacts even when this stage fails after execution starts.

## Assumptions

1. The first valid PX4 local-position sample represents the scenario home origin.
2. The deterministic scenario is a straight outbound leg, so radial distance is a valid
   outbound mission-progress proxy.
3. PX4 and `px4_msgs` use matching v1.17.0 message definitions.
4. The integration uses one PX4 vehicle with system/component IDs set to 1.
5. ROS 2 and PX4 SITL use DDS domain 0 unless both are explicitly reconfigured together.
6. The core battery capacity, health, reserve, energy coefficients, risk threshold, and
   wind uncertainty are research configuration inputs, not values identified for x500.
7. The core risk model remains two-dimensional. PX4 altitude is adapted and published,
   but the supervisor passes only horizontal XY position to the existing risk equations.
8. ROS wall-clock execution time is used for decision-time evolution; Gazebo lock-step
   time is not currently bridged into the research node.
9. When PX4 wind estimation is unavailable, configured fallback wind is an experiment
   input rather than telemetry evidence.

## Validation attempt on 2026-09-24

The implementation was submitted to the repository's existing `research-ci` workflow
and the new `ros2-px4-sitl-ci` workflow. The available GitHub-hosted runner did not
actually start either job. On `research-ci` run 89 and `ros2-px4-sitl-ci` run 3,
GitHub reported an empty runner name and zero executed steps for every runnable job; the
dependent PX4/Gazebo SITL job was therefore skipped. This is an infrastructure/runner
allocation result, not evidence that the source build passed or failed.

The interactive execution host available during implementation is Debian 13 rather than
Ubuntu 24.04 and does not provide `ros2`, `colcon`, `gz`, or
`MicroXRCEAgent`. A direct dependency clone also failed because that host could not
resolve `github.com`. Consequently, ROS 2 compilation and Gazebo/PX4 execution could
not be substituted onto that host.

A repository diff from `main` to the integration branch confirms that no file under
`risk_rth/` is modified. That verifies preservation of the mathematical source, but it
is not runtime validation.

Current validation status:

- core mathematical source unchanged: **verified by repository diff**;
- ROS 2 package build: **not executed because no compatible runner was allocated**;
- ROS 2 package tests: **not executed for the same reason**;
- PX4/Gazebo SITL scenario: **not executed; the dependent job was skipped**;
- hardware or real flight: **outside scope and not attempted**.

The pull request remains a draft until a compatible runner completes the build/test stage
and the headless SITL probe.

## Known validation limits

- No physical vehicle is used.
- No hardware-in-the-loop test is claimed.
- No real-flight validation is claimed.
- No platform identification/calibration is claimed.
- No formal or regulatory safety guarantee is claimed.
- Alternate-site, hold, reduced-speed, and wind-aware route actions do not yet have
  validated PX4 execution mappings.
- A passing deterministic SITL run would validate software/data-flow integration for that
  configuration; it would not validate real-world probability calibration or safety.

## External references

- PX4 ROS 2 user guide: https://docs.px4.io/main/en/ros2/user_guide
- PX4 ROS 2 message translation: https://docs.px4.io/main/en/ros2/px4_ros2_msg_translation_node
- PX4 Gazebo simulation: https://docs.px4.io/main/en/sim_gazebo_gz/
- ROS 2 Jazzy installation: https://docs.ros.org/en/jazzy/Installation.html

## Revalidation attempt — 2026-12-14

The original September SITL run can no longer be retried (GitHub's workflow retry time limit). This documentation-only commit requests a fresh PR workflow run. The integration remains draft and simulation-only until ROS build/tests and the headless SITL probe actually succeed. The empirical wind replay work on main is separate; its input is not yet a physical Gazebo disturbance. No new runtime evidence is claimed here.

## Navigation visualization (RViz2)

The read-only navigation_view node publishes actual PX4 SITL position history as nav_msgs/Path on /uav/navigation/trail, and home plus selected XY destination as markers. The visualization frame is right-handed east/north/up, distinct from the core research frame; identity pose orientations are placeholders, not measured attitude. Goal markers are projections at z=0, not commanded flight waypoints. The node does not plan or command flight. PX4 remains responsible for native flight navigation; no Nav2 ground-robot controller is used. Start the optional GUI after building and launching the scenario:

```bash
rviz2 -d "$(ros2 pkg prefix --share uav_bringup)/config/sitl_navigation.rviz"
```

Or enable rviz:=true in px4_risk_sitl.launch.py. Headless CI leaves RViz disabled. This source is not yet a captured or validated SITL visualization. Record actual runs with ros2 bag record /uav/state /uav/battery /uav/wind /uav/mission_supervisor/decision /uav/navigation/trail /fmu/out/vehicle_status_v1; preserve logs and Git revision before publishing screenshots or video.

For a desktop with graphical display support, use `SITL_GUI=1 SITL_RVIZ=true scripts/sitl/run_scenario.sh high_risk`. These options are opt-in and do not alter the headless verifier. GUI execution remains unverified.

## Flight evidence and strict return verification

Each run creates a unique evidence directory with exact Git revision, scenario YAML and JSONL messages from the actual ROS topics (state, battery, wind, decisions, PX4 status). No synthetic fallback is used for the recorded position. The headless verifier now defaults to an ordered criterion: armed outbound >=10 m and >=2 m altitude, then direct-return decision, then native AUTO_RTL, then disarmed within 5 m horizontally and 1.5 m vertically of the integration origin. This is a conservative telemetry proxy, not a land-detector or proof of physical safety. `REQUIRE_HOME_DISARM=false` selects the original mode-transition smoke test only. The new strict criterion and recorder have not yet been executed in SITL. Raw evidence and logs are uploaded even on CI failure.

Render actual recorded position and telemetry after the run with `python3 scripts/sitl/render_flight_evidence.py results/sitl/high_risk/evidence.XXXXXX` (replace the directory with the actual run directory). CI uploads trajectory.png, telemetry.png and summary.json where actual PX4 position samples were recorded, along with raw JSONL and logs. A plot is not a successful probe; failed runs are retained, and no placeholder trajectory is generated.

## DDS build resilience

Two hosted SITL jobs stopped during the standalone Fast DDS build after runner shutdown (exit 143), before any Gazebo flight. CI now opts into `AGENT_USE_ROS_DDS=1` to build the pinned v2.4.3 Agent against the compatible DDS/CDR packages already installed by ROS 2 Jazzy. This uses the Agent's supported CMake flags and keeps the standalone build available by default for local users. Parallel Agent compilation defaults to two jobs. Linkage is recorded and unresolved shared libraries fail the build; the Agent help invocation checks the executable can start. This is a proposed infrastructure mitigation, not a confirmed resolution or completed SITL flight. Reference: https://docs.px4.io/v1.16/en/middleware/uxrce_dds#build-run-within-ros-2-workspace

Agent v2.4.3 returns status 1 after successfully printing top-level help (`AgentInstance::create` returns false in the HELP case; `main` returns 1). The startup diagnostic now accepts status 0 or 1 only with the expected help content, rejects other errors, and archives the help log. This is an executable diagnostic, not a DDS communication or flight test. Six mocked CLI regression cases cover the status/content contract.

## PX4 v1.17 topic version contract

Pinned PX4 v1.17.0 appends `_v1` for the nonzero MESSAGE_VERSION of VehicleLocalPosition, VehicleStatus and BatteryStatus. All scenario, adapter, probe and recorder subscribers now use the corresponding versioned DDS names. Wind and the command/setpoint topics retain unversioned names (zero or absent MESSAGE_VERSION). This corrects the pinned interface contract; actual message exchange is still awaiting SITL validation. Sources: [PX4 topic name generation](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/utilities.hpp) and [pinned message definitions](https://github.com/PX4/px4_msgs/tree/v1.17.0/msg).

## Local reproducibility launcher

`bash scripts/sitl/local_sitl.sh check` reports installed tools without changing the host. Install ROS 2 Jazzy from the official Ubuntu 24.04 instructions first. `setup` installs the listed packages with sudo, prepares the pinned dependencies (reusing ROS DDS by default), resolves rosdep, builds the workspace and prebuilds PX4 SITL. `verify high_risk` runs the existing strict verifier and renders recorded telemetry only; `gui high_risk` launches a separate graphical run. Each creates a new `results/sitl/high_risk/local.*` directory with source and dependency revisions, working-tree status, logs, exit status, and available telemetry. No actual flight or local installation is claimed by this launcher change. GUI run success is not a strict return verification. Hosted runner failures without steps/logs remain unresolved.

### Probe startup ordering

The headless verifier starts the observer before launching the mission nodes and waits for a unique readiness marker. A missing marker or an early probe exit stops the run before the scenario is launched. The marker confirms subscription construction, not DDS discovery; runtime message delivery and flight verification still require SITL. The probe timeout now includes mission-node startup. The probe's exit code and logs are preserved.

### Command acknowledgement evidence

The executor status `published:<action>:<description>` denotes publication of a ROS command only (previously labelled `executed`). The read-only recorder also observes `/fmu/in/vehicle_command` and `/fmu/out/vehicle_command_ack` (both unversioned for the pinned PX4 v1.17 messages). It stores raw command IDs, source/target identifiers where available, result codes, result parameters and timestamps in JSONL. Best-effort volatile subscriptions intentionally avoid requesting historical command replay, but individual observations can be missed. An acknowledgement is not proof of home arrival or a uniquely matched request; the ordered home-disarm probe remains the separate recovery criterion. This change adds evidence instrumentation only, not a new flight control policy. Runtime validation is pending.

### Isolated Gazebo desktop video recording

The CI now runs the strict verifier with the real Gazebo GUI on Xvfb by default; manual workflow dispatch can select headless mode. The capture wrapper uses Openbox, wmctrl and FFmpeg x11grab (1280x720, 15 fps), software rendering, and an isolated display. It retains status/logs and produces a candidate MP4 only with strict probe success, a seen Gazebo window, matching telemetry and a valid video stream. A window title and probe are not proof that the aircraft is visible in the capture; manually review the candidate and corresponding telemetry before embedding it in README. Local fixture checks exercised actual X11/FFmpeg capture and rejection of failed verifier, absent window and absent telemetry, but used a dummy window and are not Gazebo validation. No fixture video is published. Reference: https://docs.px4.io/v1.17/en/sim_gazebo_gz/index and https://ffmpeg.org/ffmpeg-devices.html#x11grab.
