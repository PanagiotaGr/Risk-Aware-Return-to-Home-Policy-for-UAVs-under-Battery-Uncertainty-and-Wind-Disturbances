# Integrated validation gates

These gates are cumulative, not interchangeable. This branch is a simulation-only
research change. It does not authorize or demonstrate physical flight.

| Stage | Existing evidence | Acceptance for advancement |
|---|---|---|
| Sequential supervisor | Synthetic 2D execution of a subset of actions | Destination identity, finite inputs, per-action energy forecasts, matched outcomes, negative cases |
| ROS 2 / PX4 / Gazebo | ROS build and successful synthetic route fixture; strict native RTL timeout | Strict ordered outbound, model-triggered recovery, native RTL and near-home disarm; preserve telemetry and native ULog |
| RGB-D / RTAB-Map | Moving-camera lab; airborne tracking failure | Registered images, valid intrinsics and timestamps, airborne tracking and nonempty map, independently synchronized held-out pose accuracy |
| Synthetic map | Successful route fixture with injected trigger | Reproduce and retain route evidence; separately test unknown space, obstacle clearance and invalidation |
| Measured logs | CMU segment energy and AMOVFLY replay | Chronological held-out evaluation, uncertainty and per-flight clustering; distinguish replay from controller outcomes |
| Integrated SLAM/RTH | Not verified | Same run must demonstrate airborne mapping, independent alignment, observed free-space route, non-injected risk decision, actual execution and recovery; verify negative cases |
| Physical UAV | Not demonstrated | Platform-specific identification, independent safety review, hardware-in-the-loop, authorization, supervised controlled testing and actual archived telemetry |

## Current corrective work

- Preserve the exact assessed destination on each recovery action so that selected
  score, probability, energy and destination cannot refer to different alternates.
- Reject nonfinite policy inputs.
- Isolate plot generation from ROS/system Python dependency conflicts. This addresses
  the renderer import failure, not the flight timeout.
- Add an offline held-out translation accuracy evaluation for independently
  synchronized and camera-extrinsic-corrected pose pairs.

## Evidence and reproduction

Last strict native RTL failure:
https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/49488439049

The probe reported state=True, action=False, OFFBOARD, outbound=False,
rtl_after_decision=False, home_disarmed=False. Do not weaken the acceptance probe
or change thresholds to manufacture success. Retain the failed run as evidence.
The exact cause of the missing departure requires runtime diagnostics.
The separate synthetic route fixture does not establish SLAM-guided flight.

Run focused tests and existing full CI:

    pytest -q tests/test_sequential_supervisor.py tests/test_slam_trajectory_evaluation.py
    ruff check risk_rth tests scripts
    black --check risk_rth tests scripts
    pytest -q

For SLAM accuracy, prepare CSV columns
`t_s,slam_x,slam_y,slam_z,ref_x,ref_y,ref_z` in metres with strictly increasing
timestamps, verified matching times and measured camera-to-reference extrinsics.
Fit rigid SE(3) only on an initial noncollinear segment. The later samples are
held out; no scale fitting or evaluation-set alignment is allowed.

    python -m scripts.evaluate_slam_trajectory pairs.csv --fit-count 100 --output results/slam/accuracy.json

Record the clock synchronization method, pairing tolerance, sample coverage,
reference source, extrinsic calibration, frame convention, revision and input
hash. This CLI does not extract rosbag data or establish synchronization by
itself. Its relative-displacement metric is translation-only, not full SE(3) RPE.

## Physical validation boundary

No physical UAV is accessible through this repository. Do not enable simulation
executors on aircraft or infer deployment readiness from software tests.
A qualified operator and independent safety reviewer must approve the actual
platform, test environment, fail-safe design and local regulatory requirements
before any flight. Preserve failures, near misses and environmental conditions
as well as successes.
