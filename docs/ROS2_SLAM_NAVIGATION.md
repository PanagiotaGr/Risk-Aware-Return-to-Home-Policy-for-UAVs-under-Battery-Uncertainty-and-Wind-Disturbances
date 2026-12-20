# ROS 2 / Gazebo perception and navigation — phase 1

Status: implementation candidate, not runtime validated. Simulation only.
The existing risk_rth core, PX4 executor and main branch are unchanged.

## Dependencies

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, PX4 v1.17.0, px4_msgs v1.17.0.
Use the existing local_sitl.sh check/setup procedure. Install optional
perception dependencies explicitly:

    sudo apt update
    sudo apt install ros-jazzy-ros-gz-bridge ros-jazzy-rtabmap-ros ros-jazzy-tf2-ros

Rebuild after switching to this branch (bash scripts/sitl/build_ros2.sh).
The existing uav_bringup CMake install rule includes the new launch file.

## Run camera-equipped SITL

For a complete local PX4/Gazebo/ROS 2/SLAM run, use the repository wrapper:

    INSTALL_SYSTEM_DEPS=1 scripts/sitl/prepare_dependencies.sh
    scripts/sitl/build_ros2.sh
    scripts/sitl/run_local_flight_slam.sh

The wrapper uses the pinned `gz_x500_depth` target, prepares a disposable
registered RGB-D camera, starts the native PX4/Gazebo flight verifier, launches
RTAB-Map through ROS 2, records the topics and requires both the flight and
perception probes to pass. It never substitutes the illustrative GIF for a
runtime result.

For a manual run with already prepared dependencies, the lower-level commands
below remain available.

Terminal 1, use a dedicated simulator host/domain and no physical vehicles:

    export ROS_DOMAIN_ID=42
    PX4_TARGET=gz_x500_depth bash scripts/sitl/local_sitl.sh gui nominal

The existing scenario still controls flight and native PX4 recovery, not SLAM.
The default world may lack enough visual texture for useful odometry. Do not
interpret a failed or empty map as success. For initial sensor checks an
unarmed simulator can instead be started using the PX4 make target directly.

Terminal 2, same ROS domain:

    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    export ROS_DOMAIN_ID=42
    gz topic -l
    gz topic -i -t /clock

Find actual RGB image, registered depth, RGB CameraInfo and clock topics
using gz topic -l and gz topic -i -t <topic>. A model name alone does not
establish RGB/depth registration. Check sensor calibration, optical frame,
image sizes and correspondence. If depth is not registered, add a registration
stage (or a single co-located RGB-D sensor) before proceeding. The launch does
not perform image registration; the acknowledgement is explicit.

    mkdir -p results/slam
    RUN=$(mktemp -d "$PWD/results/slam/run.XXXXXX")
    read -r -p "Gazebo RGB topic: " RGB
    read -r -p "Gazebo registered depth topic: " DEPTH
    read -r -p "Gazebo RGB CameraInfo topic: " INFO
    read -r -p "Gazebo clock topic: " CLOCK
    ros2 launch uav_bringup rgbd_slam.launch.py \
      gz_rgb:="$RGB" gz_depth:="$DEPTH" gz_info:="$INFO" gz_clock:="$CLOCK" \
      registered_rgbd:=true database_path:="$RUN/map.db"

Run only one clock bridge per ROS domain. Confirm the installed ros_gz_bridge
supports override_frame_id. Do not use that option to disguise a sensor
extrinsic or image-registration mismatch.

## Inspect and record

In RViz2 set Fixed Frame to slam_map. Add TF, Odometry (/uav/slam/odom)
and PointCloud2 using the actual RTAB-Map cloud_map topic if advertised.
Check:

    ros2 topic hz /uav/slam/rgb/image
    ros2 topic hz /uav/slam/depth/image
    ros2 topic echo --once /uav/slam/rgb/camera_info
    ros2 topic hz /uav/slam/odom
    ros2 run tf2_ros tf2_echo slam_map slam_camera_body
    ros2 topic list -t

Record synchronized sensor data, TF, odometry and the actual supervisor
decision with ros2 bag record; preserve the database and PX4 evidence.
Check camera motion against reference pose, visually inspect map and measure
trajectory error (ATE/RPE after documented alignment). Record failures too.

## Frame contract

slam_map -> slam_odom -> slam_camera_body -> slam_camera_optical.
This branch estimates camera motion in six degrees of freedom. It does NOT
claim that slam_map is aligned with PX4 NED or the research north/east/up
home frame. The camera-body origin is the optical center with FLU axes.
A measured camera-to-aircraft transform and a validated map-to-local alignment
are prerequisites for any closed-loop planner. No fake identity transform
between SLAM and PX4 frames is published.

## Integration roadmap / acceptance

1. Reproduce the existing strict SITL recovery and collect actual flight logs.
2. Validate RGB-D registration, timestamps, TF and nonempty 3D mapping with
   independent pose reference. This branch is a starting point for step 2.
3. Add a dedicated obstacle-rich world and verified 3D sensor mounting;
   incorporate 3D occupancy, accounting for unknown space and vehicle size.
4. Implement a simulation-only aerial planning interface and independently
   validate planned routes, frame conversions, collision clearance and
   controller integration. Nav2 is planar; do not treat it as a 3D planner.
5. Connect candidate route energy to the unchanged Monte Carlo supervisor;
   test native RTL, route-based return and emergency policies separately.
6. Apply physical Gazebo wind, distinguish simulated measured wind from the
   configured fallback, and compare policies across identical seeds.
7. Save actual rosbag, maps, plots, simulator video, software revisions,
   metrics and failed-run logs. Do not claim real-flight safety.

References:
- https://docs.px4.io/v1.17/en/sim_gazebo_gz/vehicles
- https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge
- https://github.com/introlab/rtabmap_ros/tree/ros2

## GitHub-hosted independent perception test

The workflow gazebo-rgbd-slam-lab runs a self-contained SDF laboratory
with a co-located RGB-D sensor and moves the camera rig through a scene.
It requires real camera messages, valid intrinsics, odometry displacement
and a nonempty mapped point cloud; the JSON report and RTAB-Map database
are uploaded as artifacts. The fixture is NOT a flight, and the smoke
test does not measure pose accuracy or prove registration. The separate
existing ros2-px4-sitl-ci workflow is responsible for PX4 flight evidence.
Neither passing result alone demonstrates autonomous SLAM-guided flight.

## Offline 3D navigation reference

A separate reproducible graph experiment is now available:

    python -m pip install -e '.[dev]'
    pytest -q tests/test_voxel_reference.py
    python scripts/run_voxel_reference.py --output-dir results/voxel-reference

It compares shortest and nominal-energy paths in an explicitly known-free
voxel graph (six-connected edges and conservative clearance erosion).
Unknown space is blocked. Route energy sums the existing horizontal energy
model and an explicit, uncalibrated vertical-energy-per-metre assumption.
Both candidates share battery and wind Monte Carlo draws; the existing
Wilson lower-bound criterion rejects candidates below the threshold.
The benchmark records all candidate outcomes and rejected cases, not just
successful routes. These paths are not dynamically executable trajectories;
they do not come from RTAB-Map and do not control PX4. The estimated risk is
energy-only conditional on the model, not collision or flight-safety risk.

The GitHub workflow voxel-navigation-reference runs the unit tests and
uploads the experiment report and plot when the runner is available.

## Visualization, recorded data and physical wind

Add rviz:=true to rgbd_slam.launch.py to open its dedicated RViz2 display
in slam_map. It shows the actual RTAB-Map cloud and odometry, separately
from the existing PX4 home-ENU trail. Do not overlay frames without
validated extrinsics and alignment. The laboratory script records a
bounded-duration ROS bag (TF, odometry, camera calibration and mapped cloud;
raw images are omitted to limit runner storage).

The existing PX4 flight workflow accepts a manual gazebo_world choice:
default or windy. PX4 v1.17 provides the windy Gazebo world; the actual
aircraft response and wind estimate still require validation. A configured
risk-model fallback is not a measurement of simulated aerodynamic wind.
The strict return verifier records the world name in its evidence.
Reference: https://docs.px4.io/v1.17/en/sim_gazebo_gz/worlds

QGroundControl is optional for interactive viewing of PX4 SITL via the usual
simulator MAVLink connection; it is not installed or run by this branch.
No public network port is exposed by the added workflows.

## Integration boundary and release gate

The independent Gazebo SLAM fixture, offline voxel benchmark and native
PX4 RTL flight are three different experiments. No single result proves
SLAM-guided flight. A genuine integrated flight requires verified camera
extrinsics and map-to-PX4 alignment, a measured free-space/unknown-space
interface, dynamic trajectory feasibility and a simulation-only route
executor with single command authority and collision/failsafe tests.
These remain unimplemented; do not activate flight control from reference
paths or use this branch on a real aircraft. No results or videos are
claimed until the actual corresponding artifacts are available.

## Observed OctoMap preview (new; runtime not validated)

The optional uav_mapping_preview ROS package decodes actual full RTAB-Map
OctoMap messages (ColorOcTree or OcTree), checks frame and resolution,
samples bounded known-free cell centers, and publishes a separate geometric
reference path. Unknown voxels are never converted to free cells. This is
a read-only laboratory map preview, not aircraft navigation or an energy
risk estimate in PX4 coordinates. The map is not assumed to be north-aligned.

Install the package dependencies and build separately:

    sudo apt install liboctomap-dev ros-jazzy-octomap-msgs ros-jazzy-sensor-msgs-py
    source /opt/ros/jazzy/setup.bash
    python3 -m pip install --user --break-system-packages -e .
    colcon build --base-paths src/uav_mapping_preview --packages-select uav_mapping_preview
    source install/setup.bash
    ros2 launch uav_mapping_preview preview.launch.py

By default the reference path is disabled. Inspect the actual map in RViz2
first. For a controlled laboratory preview, start the exporter and preview
node separately with explicit distinct start_cell and goal_cell in slam_map
and enable_preview=true. These are voxel indices, not PX4 waypoints.
The path is cleared on map rejection, no known-free route or stale stream
while the simulator clock advances. There is deliberately no command
publisher. Validate RTAB-Map's octomap_full output and exact 0.1 m
resolution before interpreting the preview. The separate build workflow
does not by itself prove map runtime functionality.

## Offline localization accuracy and alignment

The rigid SE(3) evaluator fits only rotation and translation using a
chronological fit subset, then reports translation ATE and relative
displacement errors on a disjoint held-out subset. It does not claim
orientation accuracy, identify camera extrinsics, estimate clock offset,
or publish a live transform. The input must describe corresponding
positions of the same physical point (camera center or corrected body
origin), sampled on a verified common clock. Raw PX4 local positions are
not independent ground truth; use Gazebo reference poses for accuracy.
Do not infer a live PX4 frame from these metrics alone.

    pytest -q tests/test_pose_alignment.py
    python scripts/evaluate_pose_alignment.py --pairs matched.json --fit-count 50 --output results/alignment/report.json

Input fields: timestamps_s (ordered unique seconds), slam_xyz_m and
reference_xyz_m (Nx3 metres), common_clock_confirmed and
same_physical_point_confirmed (true only when independently checked).
Use the same sampling cadence when comparing relative displacement
metrics between runs. Save raw reference and estimator data and record
the matching procedure; the report records the input SHA256.

## Concurrent camera-equipped native RTL and SLAM capture

The flight_slam_capture.sh wrapper runs the strict native RTL verifier
on gz_x500_depth and a separate SLAM observer in the same Gazebo partition
and ROS domain. It delays the existing mission until actual camera headers
are received; it records both streams in one bag and requires both probes
to pass. It never uses the SLAM path to command the aircraft. Because the
stock x500 depth model can expose separate optical sensors, the wrapper
requires independently checked registered depth, intrinsics and exact
topic names; it does not invent these values or certify registration.

Use the existing pinned SITL setup with perception dependencies installed,
then provide GZ_RGB, GZ_DEPTH, GZ_INFO, GZ_CLOCK and REGISTERED_RGBD=true
only after reviewing calibration. Run bash scripts/sitl/flight_slam_capture.sh.
The default world may be too featureless for visual odometry; report that
failure rather than substituting a fabricated map. This combined experiment
is still runtime-unvalidated. A passing pair of smoke checks does not
establish time alignment, pose accuracy, obstacle avoidance or guided flight.

## Route tracking core

The route_tracking module defines a gravity-aligned, explicitly calibrated
map-to-PX4-NED transform and a stateful adjacent-cell tracking algorithm.
A target is latched until reached, never changed merely because the
vehicle moved away from the previous voxel centre. The tracker rejects
unknown/invalid remaining cells and rejects off-route position feedback.
Nine focused tests passed in an isolated Python 3.13/NumPy environment
(2026-12-14); they test transforms, validation, waypoint state and an
ideal bounded-step feedback plant. These are not ROS or flight tests.

## Live energy-risk route planning and experimental SITL handover

A new risk_route_sitl ROS node consumes the observed known-free voxels,
namespaced PX4 position/status, battery/wind observations, and the original
mission supervisor's home-recovery decision. It transforms between an
explicitly calibrated gravity-aligned map and PX4 local NED, rotates wind
into map coordinates, computes candidate paths on clearance-eroded known
space, and re-evaluates remaining path energy with updated common-random
Monte Carlo draws. Route planning runs on a separate worker; stale inputs,
position resets, invalid path clearance or insufficient lower confidence
bound invalidate the route. The node only handles a home hover target,
not alternate or emergency land commands. Energy risk is conditional on
the existing model; this does not prove dynamic clearance or safety.

The default mode is read-only and requires a real independently checked
calibration and goal. The example risk_route_sitl.yaml intentionally
refuses to start until these are supplied. Use matching RTAB-Map grid
resolution and exporter resolution (0.5 m or larger for command tests).
The stock 0.1 m laboratory preview remains unchanged. The mapping
preview's bounds must cover the selected flight and home hover point.

Launch with the existing isolated SITL DDS namespace uav_route_sitl
(PX4_UXRCE_DDS_NS=uav_route_sitl); no physical aircraft or shared DDS
network. Use the existing research configuration and a copy of the
example route configuration with independently verified calibration.

    ros2 launch uav_bringup risk_route_sitl.launch.py \
      research_config:=/absolute/path/high_risk.yaml \
      route_config:=/absolute/path/verified-route.yaml

The launch intentionally does not start the old scenario or mission
executor. The new node publishes the screened path in slam_map and a
status topic. It does NOT arm or change PX4 flight modes. Command mode
is an unvalidated experimental handover interface limited to an isolated
GitHub runner, local-only DDS discovery and the dedicated namespace. It
requires an already armed OFFBOARD simulator, no competing ROS command
publisher, and all input and risk gates. Loss of a gate stops setpoints
and latches a fault after commands have begun; the native PX4 offboard-loss
response must be independently configured and tested. This is not a
guaranteed safe fallback or an operational controller.

Full autonomous takeoff/exploration/handover/landing and verification of
camera extrinsics, live alignment and dynamic obstacle clearance are still
missing. Do not enable execution merely by toggling the example flags.
See PX4 v1.17 Offboard documentation and uXRCE-DDS namespace documentation.

## Isolated PX4 route-execution fixture

The px4-route-execution-fixture GitHub workflow builds the actual pinned
PX4/Gazebo and ROS stack and runs a separate experimental x500 test in the
default empty world. The fixture supplies a **synthetic** known-free grid
with a virtual forbidden region and a labeled injected home-recovery
decision. It uses actual PX4 position and battery telemetry (wind fallback
may be configured), takes off and reaches an outbound hover, hands over
only after an approved geometric/energy route is available, then expects
tracked return to the home hover and native landing/disarm. It rejects
unexpected loss of offboard, an invalid reference path, entry into the
virtual forbidden region, stale telemetry and timeout. The experiment
records the route, actual position samples, ROS bag, logs and gate result.
The simulated region is NOT a physical obstacle, the injected trigger
is NOT a measured supervisor result and the map is NOT a SLAM map.
This workflow is a proposed executable runtime test and has not passed
until a real runner produces its recorded evidence. It does not replace
the separate camera-equipped observed-SLAM experiment.

## Verified focused offline results

A hash-checked nine-file Python subset was executed independently with
Python 3.13.5 and NumPy 2.3.5. The 15 tests from test_route_tracking.py and
test_voxel_reference.py passed. The same 90-case parameter grid as the
reference benchmark was evaluated directly: 60 route decisions were
rejected at SoC 0.08/0.15, and 30 shortest paths selected at SoC 0.5.
No superiority of the energy-aware candidate was established in this
particular synthetic grid. The separate synthetic fixture path contained
15 cells (7 m) with a model-conditional Wilson lower bound of 0.99255.
See evidence/voxel_navigation/offline_summary.json for the exact tested
blob hashes and parameter grid. No Gazebo trajectory or video is claimed.

## README video evidence workflow

The new capture_ros_desktop.sh records the real X11 desktop using FFmpeg
and tiles actual Gazebo and RViz2 windows. It checks the experiment exit
status, both windows, complete recording, nonempty SLAM cloud and (flight
mode) both strict probes and PX4 telemetry. It generates candidate.mp4,
preview.gif and a source-revision/SHA256 manifest only after those gates.
A human must inspect the footage and match its metadata before embedding
it in README. The lab is a moving camera fixture, not aircraft flight.
The separate flight-slam-video manual workflow requires verified camera
registration and actual Gazebo topic names. Its output is concurrent native
RTL and SLAM, not autonomous SLAM-guided flight. No automatic publishing
or repository write permission is granted to the capture workflows.

The previous accessible SITL log (run 49251292509, job 151528476115)
shows exit 143 due to a runner shutdown during Fast DDS compilation.
Recent failed jobs lack logs/artifacts; their root causes remain unknown.
The workflows now install the Jazzy DDS libraries explicitly and disable
the unused XRCE Agent P2P profile for this UDP simulation; runtime
verification is still required. The lab runs once per pull request instead
of twice for the same branch push. Capture failures retain available logs.

After reviewing a successful flight capture, the README publication helper
checks capture/probe status, nonempty telemetry, Git revision, media sizes,
file signatures and SHA256 hashes, copies the actual GIF and MP4, and
replaces only the marked README section:

    python scripts/sitl/publish_readme_media.py --capture results/ros2-video/flight --reviewed

The review flag is an explicit human assertion, not automated evidence of
visual correctness. Commit the media and updated README together after
review. The helper rejects a lab capture as a flight. Its four isolated
synthetic filesystem tests passed locally (no real flight or video tested).

## CI repair follow-up

The Python 3.13 matrix installs NumPy 2, which no longer exposes np.math.
The existing 2D return path calculation now uses standard-library math.erf;
a focused regression verifies the zero-margin probability. The local
NumPy 2.3.5 run passed and both regression source blob hashes matched GitHub.
The new benchmark removed an unused NumPy import and moved Agg backend
selection inside main; selected new sources have been reformatted. Full
Ruff/Black verification is pending a runner (not installed locally).

The pinned XRCE Agent's CMakeLists supports direct compilation with
UAGENT_SUPERBUILD=OFF and system DDS/CDR/logger dependencies. The Jazzy
build path now explicitly selects those options and installs libspdlog-dev.
No DDS tests are bypassed. The camera lab uses contrast panels and waits
for received camera/odometry data before moving the fixture. The changes
require Gazebo runtime validation. Recent CI job failures still contain
no accessible steps or logs. The earlier confirmed runner shutdown is
not proof that all later failures have the same cause.

## Registered RGB-D flight experiment

The pinned PX4 Gazebo model revision `b6127f4ec20de867e215fb5f78ae88b80f371909`
uses a separate 1920x1080 RGB camera and a 640x480 depth camera with different
fields of view. Relabeling their frames does not register them. The experimental
PR workflow prepares a single idealized Gazebo RGB-D sensor in a disposable
dependency checkout, with a shared 640x480 image geometry and ground features
for visual tracking. It records the original and modified SDF and source hashes.
The existing high-risk PX4 native RTL probe and independent SLAM probe still
have to pass; this is not closed-loop SLAM-guided flight. Runtime topic discovery,
odometry and visual review remain mandatory. No original PX4 hardware model
or real flight configuration is modified.

The route fixture's real build log (run 49331279518, attempt 1) showed fmt v9
rejecting the XRCE Agent endpoint types. The dependency preparation now builds
upstream-requested spdlog v1.9.2 (commit eb3220622e73a4889eee355ffa37972b3cac3df5)
with bundled fmt and supplies its exact CMake package directory; system Fast DDS
and Fast CDR remain enabled. This keeps the logger and its diagnostics enabled.
Runtime and build validation of the fix remain pending.

## PX4 preflight evidence and CI GCS link

Run 49335665652 built PX4 and delivered 571 VehicleStatus messages in its
recorded bag; all were disarmed with pre_flight_checks_pass=false and
GCS connection lost (565 were OFFBOARD). The combined camera run 49335665833
also discovered registered RGB-D and clock, but the aircraft did not depart.
PX4 v1.17.0's rcAndDataLinkCheck requires a GCS link when NAV_DLL_ACT is enabled.
The CI-only loopback MAVLink listener therefore supplies normal GCS heartbeat
and logs actual status text. It never writes parameters or issues flight commands.
The scenario waits for fresh PX4 feedback, confirmed OFFBOARD and passing
preflight checks before requesting normal arming; it does not force-arm.
The daemon wrapper uses the upstream supported -d option to avoid the
multi-gigabyte interactive shell EOF prompt flood seen in failed artifacts.
The fix needs new real runtime verification; no flight result is claimed.

## Full-HD inspection-site presentation

The flight-video experiment now requests a 1920×1080 X11 desktop at 15 fps
with 60% of the width assigned to Gazebo, a close aircraft-follow camera, and
a separate flight-scale RViz profile. The original generated inspection-site
SDF contains an H-marked launch apron, access road, warehouses, trees and
solar arrays. These are synthetic visual-only assets, not mapped real buildings
or physical collision obstacles. Existing simulation collision geometry is
retained. The video encoder trims the actual two-window interval and selects
a short real-frame motion excerpt; it records edit timing and hashes.
No AI-generated footage or invented telemetry is used. Hosted CI still uses
software rendering; actual rendering performance and final visual quality
require a successful runtime capture and review.

## Full-HD runtime diagnosis

Run 49347515030 produced genuine 1920x1080 footage of the new inspection site but remained disarmed. The 231 recorded status messages had median receipt interval 1.267 s, maximum 1.440 s, exceeding the previous 1 s startup gate. The high-risk SITL profile now uses 2 s for startup status age and logs feedback age, retaining valid position and PX4 preflight checks. The route fixture (49341422497) armed and began a 15-cell return but latched risk_assessment_expired. Additional logging distinguishes assessment age from belief changes; the existing 5 s validity and belief thresholds remain unchanged. Both new runtime outcomes remain unverified.

## Battery telemetry loss: actual flight 49347515042

The drone armed and flew up to 428.832 m from the integration origin. Only six valid adapter battery samples were recorded (last at 10.937 s); the old planner continued with this stale fraction until an emergency-land decision at 49.400 s. PX4 accepted command 21, logged landing and disarm; the strict home-return probe failed. See the [diagnostic report](../evidence/sitl_diagnostics/flight_49347515042.json). A missing or invalid battery sample is now treated as unknown, not as the previous measurement. In the PX4 SITL adapter path a 3 s receipt-age gate is applied before arming and energy evaluation; while armed with fresh position feedback, invalid/expired battery or wind latches ABORT_MISSION (native PX4 LAND), with unknown probabilities rather than fabricated values. The recorder observes raw PX4 battery status even when invalid. PX4's own checks remain enabled. This addresses stale-input handling, not the underlying cause of missing battery telemetry; new runtime verification is required. The telemetry renderer explicitly registers the 3-D axes class to address the observed projection error.

## Native firmware evidence on failed or successful SITL attempts

All three PX4 runtime CI workflows now attempt to preserve native firmware ULogs and disposable simulator parameter BSON files after execution. They copy at most 64 files / 256 MiB from the isolated SITL rootfs and produce a manifest with SHA-256, byte counts, ULog magic-header check, source revision and skipped-file reasons. The header test is not a full ULog parse. The combined SLAM and synthetic-route rosbag recordings also subscribe to the raw battery_status_v1 stream; the combined bag adds failsafe flags, vehicle status and command acknowledgements. This preserves evidence needed to distinguish a PX4-side battery fault from DDS or adapter loss, without replacing missing values. The native-flight workflow retains failed raw desktop captures as diagnostics, not publishable successful-flight videos. Runtime verification of the new archive step remains pending.

## Conservative SoC reassessment for the synthetic route fixture

In run 49354801533 the 15-cell route was accepted and the armed simulated aircraft began tracking it without a virtual forbidden-cell violation. An assessment aged 0.700 s was invalidated when the logged simulated battery fraction changed from 0.7213831 to 0.7047186. Wind and uncertainty were unchanged. See [the recorded diagnostic](../evidence/sitl_diagnostics/route_49354801533.json). The updated planner evaluates the original energy/risk model at a conservative SoC floor (default margin 0.01; synthetic route fixture margin 0.04), rather than loosening its probability gate. The fixture margin is a deliberate simulation assumption based on the observed approximately 1.67 percentage-point step and is not calibrated for real batteries. An approval remains usable only while current SoC is at least the evaluated floor and existing uncertainty/wind consistency checks pass. The 5 s assessment expiry, telemetry freshness checks, clearance, and 0.95 chance threshold remain unchanged. A lower SoC cannot increase sampled available energy at fixed uncertainty and common random numbers; this is not a robust certificate for changes in wind or uncertainty. New runtime verification is pending.

## Full-HD flight after startup timing correction

Run 49354838521 (main revision `6b416ec43d1d35ee3bfbe4daec412490e75919e5`) recorded actual armed flight, 10.050 m maximum altitude and 240.388 m maximum horizontal displacement. The original artifact contains the 334.534 s 1920×1080 desktop recording. The native landing command was accepted, but the strict ordered return-to-home probe failed. At 56.884 s of recorder receipt time the supervisor selected emergency landing; the nearest recorded state was 209.068 m from the origin. The latest received battery fraction was 0.63924. The preceding continue action reported 0.978515625 safe-return probability; the next selected emergency action's reported zero is not a home-route estimate. RTAB-Map initially reported high feature quality on the ground, then insufficient inliers and lost visual odometry during aircraft movement. The perception probe recorded 251 RGB images and 285 depth images but only 41 maximum cloud points and negligible estimated displacement. [Exact diagnostic metrics and source hashes](../evidence/sitl_diagnostics/flight_49354838521.json). Further changes to the controller and perception profile should be assessed against these measured failures, not treated as cosmetic video corrections. The already-running newer experiments include battery freshness and conservative reassessment fixes, and are not represented by this older artifact.
