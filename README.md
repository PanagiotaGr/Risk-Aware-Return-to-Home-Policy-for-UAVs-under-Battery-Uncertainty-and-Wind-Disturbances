<div align="center">

# RiskAwareUAV-RTH

### Probabilistic mission management for UAVs under battery and wind uncertainty

[![Python](https://img.shields.io/badge/Python-3.10%2B-blue)](https://www.python.org/)
[![CI](https://img.shields.io/badge/CI-research--ci-informational)](.github/workflows/research-ci.yml)
[![License](https://img.shields.io/badge/License-MIT-green)](LICENSE)
[![Status](https://img.shields.io/badge/Status-simulation--only-orange)](#evidence-boundary)

**When should an autonomous UAV continue, return, reroute, hold, or land safely when energy and weather are uncertain?**

<img src="assets/readme/risk_aware_uav_return_map.svg" alt="Risk-aware UAV return decision map" width="100%">

[Research question](#research-question) · [Method](#probabilistic-method) · [Run](#reproduce) · [Evaluation](#evaluation) · [Status](#implementation-status) · [Roadmap](#research-roadmap)

</div>

---

## Project at a glance

RiskAwareUAV-RTH is a research framework for **risk-aware UAV mission management under battery uncertainty and wind disturbances**. It combines probabilistic energy estimation, wind-aware return-to-home reasoning, Monte Carlo risk assessment, ROS 2 replay, and controlled PX4/Gazebo experiments.

The decision layer is designed to evaluate whether a UAV should **continue, return, reroute, hold, or land**, based on predicted energy demand, uncertainty, wind conditions, and the estimated probability of a safe return.

### Key results

| Area | Result |
|---|---|
| Held-out energy evaluation | Energy MAE reduced from **5.056 Wh to 0.574 Wh** after training-only calibration (**88.65% reduction**) across **195 measured flight segments** and **164,276 selected telemetry samples**. |
| Generalisation protocol | Chronological split with **148 training** and **47 held-out** flight segments. |
| ROS 2 replay | **2,486 / 2,486** recorded telemetry samples reproduced in exact order with exact numerical contents. |
| PX4 route execution | Controlled synthetic-map return experiment achieved **0.138 m** final horizontal error relative to the fixture home-cell centre. |
| Wind-aware assessment | **72 simulated policy trials** using measured wind magnitudes and explicitly documented counterfactual conditions. |

### Technologies

Python · ROS 2 · PX4 · Gazebo · RViz2 · RTAB-Map · Monte Carlo simulation · Probabilistic modelling

> **Evidence boundary:** Real-flight data are used for offline energy-model evaluation and telemetry replay. The PX4 result is a controlled synthetic-map simulation. The repository does not claim physical-aircraft efficacy, closed-loop real-world RTH safety, or certification.

---

## Real measured UAV data — empirical evidence

**Physical flight measurements and simulator output are different evidence.** The
repository analyzes recorded flights from external research datasets; it has
not yet demonstrated the complete RTH controller on a physical aircraft.

| Evidence | Source and scope |
|---|---|
| CMU DJI Matrice 100 | [Original dataset (DOI)](https://doi.org/10.1184/R1/12683453) · [Data paper](https://doi.org/10.1038/s41597-021-00930-x) · [Derived flight-level CSV](evidence/real_flight/cmu_12683453/flight_metrics.csv) · [Battery segments CSV](evidence/real_flight/cmu_12683453/battery_segments.csv) |
| Measured energy model | 195 eligible flight segments; 164,276 selected telemetry samples; 148 training / 47 chronological held-out segments. Energy MAE: 5.056 Wh baseline vs 0.574 Wh after training-only calibration. [Report](evidence/real_flight/cmu_12683453/report.json) · [Method and archive hash](docs/REAL_FLIGHT_VALIDATION.md). |
| AMOVFLY | [Pinned original research logs](https://github.com/YujiaoHu/AMOVFLY-Dataset/tree/67069ed00ddbebd62b71aa9bb1272415e9b15ff8) · [Measured wind inputs and 72 simulated policy trials](evidence/real_flight/amovfly/directional_wind_replay.json) · [Recorded voltage/current and battery indicator study](evidence/real_flight/amovfly/battery_indicator.json). |

![Held-out measured energy versus model predictions](evidence/real_flight/cmu_12683453/heldout_energy.svg)

The CSVs in this repository are derived segment summaries, not the original
raw archives. Retrieve the primary sources using the links above; original
AMOVFLY CSVs are not redistributed without confirmed permission. The measured
wind replay uses measured magnitudes, hypothetical wind directions and a
simulated battery budget. No physical-aircraft return-success claim follows
from those counterfactual trials.

Reproduce the measured-data analysis using the official CMU archive or the
hash-checked AMOVFLY download:

```bash
python scripts/validate_cmu_dataset.py data/raw/12683453.zip results/real_flight
python -m scripts.replay_measured_wind --download
python -m scripts.evaluate_amovfly_battery_indicator --download
```

### ROS 2 replay of a physical flight log

[AMOVFLY held-out flight source](https://github.com/YujiaoHu/AMOVFLY-Dataset/blob/67069ed00ddbebd62b71aa9bb1272415e9b15ff8/FAVS/FAVS/UavG_P200A40VarS6_2.csv) · [ROS replay source](scripts/ros_measured_replay.py) · [Replay CI](.github/workflows/measured-ros2-replay.yml)

A hash-checked replay publishes the 2,486 recorded samples in order (511.590 s,
38.256 Wh integrated from measured voltage/current). The recorded position,
battery indicator and relative airflow are preserved on
`/uav/measured_replay/sample`; the recorded position trace is published to
`/uav/measured_replay/recorded_path` for RViz2. The independent ROS 2
subscriber checks exact sample order and contents. These are replay topics,
not flight-control inputs, not live physical telemetry and not a calibrated
ambient wind vector. The [actual ROS 2 run](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/49343643249) passed: **2,486 / 2,486 samples received in exact order with exact numerical contents**, at 20× playback. [Machine-readable CI report](evidence/real_flight/amovfly/ros2_replay_verified.json).

![Measured physical flight: trajectory, altitude, battery, energy and relative airflow](assets/readme/amovfly_recorded_flight.svg)

The figure is derived from the same pinned physical-flight log, using all selected samples. It is not a Gazebo recording, an RTH prediction or live physical telemetry.

With ROS 2 Jazzy sourced, run in two terminals (both using the same isolated
ROS domain):

```bash
export ROS_DOMAIN_ID=43
python -m scripts.ros_measured_replay summary --download
python -m scripts.ros_measured_replay verify
```

```bash
export ROS_DOMAIN_ID=43
python -m scripts.ros_measured_replay publish
```

For RViz2, choose fixed frame `amovfly_logged_local` and add a Path display
on `/uav/measured_replay/recorded_path` with Transient Local durability.
The path represents logged positions, not estimated SLAM poses or aircraft
attitude. No original source CSV is committed.

## Realistic PX4 simulation

[![PX4 x500 returning home in the Gazebo valley](assets/readme/px4_x500_return_home.gif)](assets/readme/px4_x500_return_home.mp4)

*Complete simulated flight, sped up: takeoff, risk-triggered return 318 m out, landing at home with 15 % battery.*

**[Full-size video (MP4)](assets/readme/px4_x500_return_home.mp4)** · [Install and fly, Windows included](docs/PX4_REALISTIC_SIMULATION.md) · [Flight records](evidence/px4_x500/flights.json)

The real PX4 v1.17 autopilot flies the x500 in Gazebo with simulated GPS, IMU, wind and a battery
drained by rotor speed. The risk-aware supervisor of this repository decides when to turn back.

```bash
scripts/px4/setup.sh                              # one time
scripts/px4/fly.sh headwind_return gui:=true
```

## Lightweight Gazebo simulation — ROS 2, no PX4 needed

[![Simulated return to home in Gazebo](assets/readme/gazebo_rth_flight.gif)](assets/readme/gazebo_rth_flight.mp4)

*One complete simulated flight (`headwind_return`, risk-aware policy, seed 7), about 8x speed. Blue is the way out, orange the way home.*

**[Full-size video (MP4)](assets/readme/gazebo_rth_flight.mp4)** · [Guide](docs/GAZEBO_SIMULATION.md) · [Results of 36 flights](evidence/gazebo_simulation/report.json)

Gazebo simulates the rotors, wind drag and a battery drained by rotor speed. The risk-aware
supervisor turns the UAV back when its estimated safe-return probability falls to the threshold.

```bash
micromamba create -f scripts/gazebo/environment.yml && micromamba activate uav-rth
scripts/gazebo/build.sh && source install/setup.bash
ros2 launch uav_gazebo rth.launch.py scenario:=headwind_return gui:=true rviz:=true
```

With a headwind on the way home, the risk-aware policy landed at home in 3 of 3 simulated flights;
a fixed 30 % battery threshold ran out of energy in 3 of 3. This is simulation evidence only.

## 3D flight simulation — ROS 2 / PX4 / Gazebo / SLAM

<!-- ROS2_MEDIA_START -->
**PX4 flight + SLAM video:** pending a successful simulated aircraft mission. The [recorded unsuccessful run](evidence/sitl_diagnostics/flight_49336926364.json) delivered RGB-D data but did not depart. The verified moving-camera laboratory is supporting simulation evidence, not real-world flight footage.
<!-- ROS2_MEDIA_END -->

### Verified PX4 route execution — successful synthetic-map fixture

[Successful runtime (49358481176)](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/49358481176) · [Measured result and provenance](evidence/sitl_diagnostics/route_49358481176.json)

![Recorded simulated outbound, return and landing trajectory](assets/readme/px4_route_verified.svg)

The PX4 aircraft completed a 15-cell OFFBOARD return and disarmed near the target.
The 476 recorded positions establish a final horizontal error of **0.138 m** relative to the fixture's home-cell center (0.25, 0.25 m), or 0.474 m from the map origin. No virtual forbidden-cell violation was reported. The native PX4 ULog was archived with a verified header and recorded SHA-256. The plotted path is a downsample of actual simulator telemetry, not a rendered flight video.

**Scope:** the known-free voxel map and recovery trigger were supplied by the test fixture. This is a successful controlled route-execution experiment, not a successful combined SLAM/native risk-triggered RTH mission or a physical obstacle test.

### Recorded Full-HD aircraft flight — diagnostic run (not a successful RTH demo)

[![Reviewed flight with recorded telemetry summary](assets/readme/px4_flight_dashboard.png)](assets/readme/px4_flight_dashboard.mp4)

**[Watch the enhanced Full-HD dashboard MP4](assets/readme/px4_flight_dashboard.mp4)** · [Source hashes and render intervals](assets/readme/px4_flight_dashboard_manifest.json) · [Reproduce the rendering](sim/media/render_flight_dashboard.py).

The enhanced 38-second clip crops the actual Gazebo viewport and adds a static telemetry summary covering the observed 82.3-second armed interval. The charts are not synchronized to individual video frames; the orange marker is the recorded emergency-land decision. The original two-window recording and animated preview remain available below. Simulation only; no successful RTH or airborne SLAM claim.



![Actual PX4 Gazebo diagnostic flight excerpt, unsuccessful RTH](assets/readme/px4_diagnostic_flight.gif)

**[Watch the Full-HD MP4 (38 seconds)](assets/readme/px4_diagnostic_flight.mp4)** · [Media provenance and SHA-256](assets/readme/px4_diagnostic_flight_manifest.json)



[**Actual Gazebo desktop video and raw evidence — Actions artifact**](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/49354838521#artifacts) · [Machine-readable flight diagnosis](evidence/sitl_diagnostics/flight_49354838521.json)

Download `flight-slam-video-candidate` and open `results/ros2-video/flight/desktop.mkv`. The real 1920 × 1080 capture lasts 334.534 s; the 32–70 s excerpt shows takeoff and outbound movement in the generated inspection site. No rendered or generated substitute footage is used.

| Observed measurement | Result |
|---|---:|
| PX4 accepted normal arming and takeoff | Yes |
| Maximum recorded height above integration origin | 10.050 m |
| Maximum recorded horizontal distance | 240.388 m |
| Recorded position / battery messages | 6,935 / 140 |
| Emergency-land command acknowledged by PX4 | Yes |
| Disarmed near home after native RTL | No |
| Airborne SLAM motion / map probe | Failed (41 maximum cloud points) |

The startup-cadence fix enabled actual aircraft departure. The supervisor subsequently selected emergency landing at about 209 m from the integration origin; the aircraft disarmed about 240 m away. Visual odometry lost feature tracking during movement. The result is a failed strict mission, not a physical-aircraft test, SLAM-guided flight or successful return. The original video is preserved in the linked artifact, subject to GitHub retention. The successful-flight media gate above remains unchanged.


<details>
<summary>Supporting evidence: RGB-D camera laboratory (not a drone flight)</summary>

![Real Gazebo RGB-D laboratory and RTAB-Map visualization](assets/readme/gazebo_slam_lab.gif)

**[Watch the full 115-second MP4](assets/readme/gazebo_slam_lab.mp4)** · [Successful CI run](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/49331279047) · [Capture provenance](assets/readme/gazebo_slam_lab_manifest.json) · [SLAM probe](assets/readme/gazebo_slam_lab_probe.json)

Actual Gazebo Harmonic / ROS 2 Jazzy / RTAB-Map / RViz2 laboratory recording. The 25-second excerpt shows visual odometry changing as the camera moves. The runtime probe received 299 RGB images, 246 depth images, 57 odometry messages and a cloud of up to 1,686 points. Observed displacement: 0.944 m. This is a moving camera fixture, not an aircraft flight or a validated SLAM-guided return-to-home.

</details>

[![Gazebo / SLAM CI](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/gazebo-rgbd-slam-lab.yml/badge.svg)](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/gazebo-rgbd-slam-lab.yml) [![PX4 SITL CI](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/ros2-px4-sitl-ci.yml/badge.svg)](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/ros2-px4-sitl-ci.yml)

| Actual capture | Evidence status |
|---|---|
| [Gazebo + RViz2 RGB-D mapping lab](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/gazebo-rgbd-slam-lab.yml) | Passed real runtime probe and reviewed MP4/GIF; not a drone flight |
| [PX4 camera flight + concurrent SLAM](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/flight-slam-video.yml) | Automatic registered RGB-D SITL experiment and optional manual workflow; aircraft flight validation pending; not SLAM-guided flight |
| [Offline navigation experiments](evidence/voxel_navigation/offline_summary.json) | 25 focused Python tests passed; 90 synthetic cases; not flight evidence |

The flight capture now requests a 1920×1080 real Gazebo/RViz desktop with a synthetic inspection site, aircraft-follow camera and a flight-scale point cloud. Buildings and landscaping are visual-only; no physical obstacle-avoidance claim. The capture pipeline produces a full MP4 and an animated GIF for inline README display after visual review. The new presentation has been exercised during actual simulated takeoff and outbound movement; successful RTH and airborne SLAM remain unverified. The [publication helper](scripts/sitl/publish_readme_media.py) checks matching flight/SLAM evidence and media hashes before adding those assets.

See [SLAM and navigation documentation](docs/ROS2_SLAM_NAVIGATION.md) for the architecture, experiment boundaries and review procedure. The RGB-D laboratory passed and has reviewed media; Python CI, the offline voxel reference, and the OctoMap package build passed. Simulated takeoff and outbound flight are observed, but successful end-to-end RTH remains pending. Earlier failures included runner startup, an unrelated APT feed, and the Agent's system fmt incompatibility.

The original ROS 2 / PX4 / Gazebo integration and RViz2 navigation visualization previously passed ROS package builds and tests. The separate SLAM laboratory now has real runtime evidence; the map-based flight controller and full SITL flight remain runtime-unverified. The Python research simulator and measured-data replays on main are reproducible separately. The [full flight evidence implementation (#83)](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/pull/83) is also merged; its executable source passed 149 Python tests and the combined ROS build. Actual PX4/Gazebo flight validation remains pending.

```mermaid
flowchart LR
    G[Gazebo x500 dynamics] <--> P[PX4 SITL navigation and flight control]
    P --> T[ROS 2 telemetry adapter]
    T --> B[Battery and wind observations]
    B --> R[Risk-aware mission supervisor]
    R --> X[Simulation-only mission executor]
    X --> P
    T --> V[nav_msgs/Path and RViz2]
    R --> V
```

| Component | Source / evidence |
|---|---|
| ROS 2 Jazzy, PX4, Gazebo integration | [Integration documentation](docs/ros2_px4_gazebo.md) |
| Navigation and trajectory visualization | [RViz2 launch and configuration](src/uav_bringup/) |
| Simulation execution and validation | [SITL scripts](scripts/sitl/) · [SITL CI](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/ros2-px4-sitl-ci.yml) |
| Measured battery and wind experiments | [Real-flight data evidence](evidence/real_flight/amovfly/) |
| Recorded 3D demo, telemetry and screenshots | [Actual RGB-D lab video](assets/readme/gazebo_slam_lab.mp4); aircraft telemetry and flight video pending |

### Launch the simulation locally from main

Use Ubuntu 24.04 with [ROS 2 Jazzy installed](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). The local launcher checks prerequisites, explicitly installs/builds dependencies in setup mode, and preserves each run separately. A graphical desktop is required only for GUI mode. The check command may report missing tools before setup. In the cloned repository:

```bash
git fetch origin
git switch main
git pull --ff-only origin main
bash scripts/sitl/local_sitl.sh check
bash scripts/sitl/local_sitl.sh setup
bash scripts/sitl/local_sitl.sh verify high_risk
# Optional graphical demonstration (separate run):
bash scripts/sitl/local_sitl.sh gui high_risk
```

Gazebo renders aircraft dynamics; RViz2 displays the actual position trail, home and selected horizontal destination. PX4 handles native flight navigation; this does not implement a Nav2 aerial planner. GUI support and full SITL execution remain pending runtime verification. For headless ordered return validation, use `bash scripts/sitl/verify_scenario.sh high_risk`. The verifier requires an armed outbound leg, a direct-return decision, native RTL and near-home disarm. `REQUIRE_HOME_DISARM=false` selects the weaker mode-transition smoke test.

Each run records actual ROS/PX4 telemetry and the scenario/revision into `results/sitl/high_risk/evidence.*`. To render the recorded evidence, pass that run directory to `python3 scripts/sitl/render_flight_evidence.py <run-directory>`. The CI uploads available logs, JSONL telemetry, trajectory and plots; no placeholder trajectory is created. [Combined SITL validation run](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/49251292509). These outputs remain pending an actual run.

### Actual Gazebo video capture (runtime validation pending)

The [SITL workflow](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/ros2-px4-sitl-ci.yml) now supports recording the real Gazebo desktop using an isolated X11 display and FFmpeg while running the strict recovery verifier. Manual runs default to `capture_video=true`; use false for headless mode. The `px4-gazebo-sitl-evidence` artifact can contain `gazebo-flight-candidate.mp4`, recorded telemetry, verification logs and video metadata. A candidate is created only after the strict probe succeeds, the capture sees a Gazebo window, and telemetry and valid video exist. It requires visual review before publication here. No actual Gazebo flight video has been obtained yet; GitHub runner startup remains blocked.

### Measured-wind replay demonstration (offline model, not SITL)

![Animated measured-wind replay — OFFLINE model, not Gazebo flight](assets/readme/measured_wind_demo.gif)

[Static figure](assets/readme/measured_wind_demo.svg) · [Derived numerical histories](evidence/real_flight/amovfly/measured_wind_demo.json) · [Reproduce PNG/MP4](evidence/real_flight/amovfly/MEASURED_WIND_DEMO.md)

**Animation evidence:** the lines are the actual numerical replay histories (simulated distance and energy). No Gazebo screenshot, rendered aircraft, or PX4 telemetry is shown. Full SITL video: pending a successful flight run.

This is an illustrative, post-hoc selected case from the already reproduced directional replay, not an actual Gazebo/PX4 flight. Measured wind magnitude comes from a pinned AMOVFLY hover log; orientation and battery budget are hypothetical. The derived histories reproduce the three committed outcomes. [Demo evidence and reproduction instructions](evidence/real_flight/amovfly/MEASURED_WIND_DEMO.md). Full 3D flight evidence remains pending.

## At a glance

| Dimension | Current repository evidence |
|---|---|
| **Battery belief** | Gaussian SoC estimator with uncertainty propagation |
| **Energy demand** | Multirotor-inspired power decomposition and 2.5D path integration |
| **Wind** | Constant, stochastic, and gust disturbances in simulation |
| **Risk** | Monte Carlo safe-arrival probability with finite-sample interval |
| **Policies** | Threshold, distance, deterministic margin, and probabilistic return baselines |
| **Validation** | Synthetic policy experiments plus offline real-flight segment-energy evaluation |
| **Boundary** | Offline energy evidence and ROS build/test validation; no completed SITL flight validation or certified safety claim |

## Research question

> **How should an autonomous UAV decide whether to continue a mission, return home, modify its route, or land at an alternate site when battery state, battery health, wind, energy consumption, and future disturbances are uncertain?**

Fixed battery-percentage triggers ignore distance to safety, wind direction, usable-capacity degradation, route-dependent energy demand, and the possibility that home is no longer the safest reachable destination. This repository studies return-to-home as a **belief-aware sequential decision problem**, not a single threshold.

## Probabilistic method

The latent mission state contains position, velocity, altitude, battery state, battery health, and local wind:

```math
x_t = \left(p_t, v_t, h_t, SoC_t, q_t, w_t\right).
```

The estimator maintains a belief over uncertain energy and environment quantities:

```math
b_t = p\left(SoC_t, q_t, C_{usable}, w_t \mid z_{0:t}, u_{0:t-1}\right).
```

For a candidate route \(\pi\), safe arrival is the event

```math
E_{required}(\pi,w,\theta_E) + E_{reserve}
\leq E_{available}(SoC,q,C_{usable}).
```

The Monte Carlo estimator approximates

```math
\widehat P_{safe}(\pi)=\frac{1}{N}\sum_{i=1}^{N}
\mathbf{1}\left[E^{(i)}_{required}+E_{reserve}\leq E^{(i)}_{available}\right].
```

Its finite-sample interval measures uncertainty in the Monte Carlo estimate; it does **not** certify that the underlying battery, wind, or energy model is correct.

## Closed-loop research architecture

```mermaid
flowchart LR
    A[Deterministic scenario + seed] --> B[Mission simulator]
    B --> C[Battery observations]
    B --> D[Wind disturbance]
    B --> E[Candidate routes]
    C --> F[SoC and health belief]
    D --> G[Wind belief]
    E --> H[Path-energy prediction]
    F --> I[Safe-arrival estimator]
    G --> I
    H --> I
    I --> J{Mission supervisor}
    J --> K[Continue]
    J --> L[Return / reroute]
    J --> M[Alternate landing]
    J --> N[Emergency landing]
    J --> O[Metrics + reports]
```

## Implemented research components

### Battery-state estimation

`risk_rth/estimation/battery_state.py` provides a transparent Gaussian/Kalman-style SoC estimator with posterior mean and variance, process uncertainty, discharge-rate uncertainty, usable-capacity uncertainty, battery-health representation, and deterministic synthetic observations.

This is not an electrochemical battery model and has not been identified from real flight data.

### Multirotor-inspired energy prediction

The expected electrical demand is decomposed into induced, profile, parasitic, vertical, avionics, efficiency, payload, and model-safety-factor terms:

```math
P = \frac{s_f}{\eta_b}
\left(P_{induced}+P_{profile}+P_{parasitic}+P_{vertical}+P_{avionics}\right).
```

The path-energy layer integrates piecewise 2.5D segments and reports distance, travel time, expected energy, uncertainty, and component-level contributions.

### Wind and disturbances

The simulator supports constant wind, Gaussian uncertainty, and sinusoidal gusts. Spatial-temporal wind fields, online wind-belief updates, wind corridors, forecast bias, and altitude-dependent wind remain research targets.

### Policies and baselines

The controlled baseline suite includes:

- fixed battery threshold;
- distance-based return;
- deterministic energy-margin return;
- Monte Carlo risk-aware return;
- oracle analysis only as a future-information upper bound.

The long-term action space is `CONTINUE`, `REDUCE SPEED`, `HOLD`, `DIRECT RETURN`, `WIND-AWARE REROUTE`, `ALTERNATE LANDING`, and `EMERGENCY LANDING`.

## Real-world telemetry: empirical energy evaluation

Offline analysis of [CMU DJI Matrice 100 flight telemetry](https://doi.org/10.1184/R1/12683453) includes **195 measured flight segments** (148 training / 47 later-date test). On the held-out set, energy MAE decreases from **5.056 Wh to 0.574 Wh** after a training-only scalar correction. RMSE decreases from 5.277 to 0.794 Wh. These are segment-energy results, not evidence of real-world closed-loop RTH safety.

![Measured and predicted energy on held-out flights](evidence/real_flight/cmu_12683453/heldout_energy.svg)

[Reproduction method](docs/REAL_FLIGHT_VALIDATION.md) · [Measured evidence and CSV](evidence/real_flight/cmu_12683453/README.md) · [Machine-readable report](evidence/real_flight/cmu_12683453/report.json)

## Reproduce

Python 3.10 or newer is required.

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e '.[dev]'
```

Verify the research software:

```bash
ruff check .
black --check .
pytest -q
```

Run one controlled experiment:

```bash
python scripts/run_experiment.py \
  --config configs/experiments/nominal.yaml \
  --output-dir results/verification/nominal
```

Run the controlled suite and generate the demonstration media:

```bash
python scripts/run_all_experiments.py \
  --output-dir results/verification/suite
python scripts/make_demo_gif.py
```

A result is not evidence unless its exact configuration, seed, command, software environment, Git revision, and output path are preserved.

## Direct-return model mismatch — synthetic evidence

The [direct-return mismatch experiment](scripts/evaluate_model_mismatch.py) compares legacy and step-energy Monte Carlo forecasts against the same realized energy-reserve event across eight stress scenarios (720 paired cases per scenario; 5,760 evaluations). Forecast models remain fixed while synthetic truth capacity, headwind or energy cost changes.

| Scenario | Legacy Brier | Step-energy Brier |
|---|---:|---:|
| Nominal | 0.2213 | 0.0424 |
| Combined mismatch | 0.5069 | 0.2700 |

Lower Brier scores are better. The step-energy estimator had lower Brier loss in all eight scenarios, but its absolute calibration deteriorated under combined mismatch. The truth generator is structurally closer to the step-energy estimator; these results do not establish real-flight safety or superiority.

See [statistical results and limitations](docs/DIRECT_RETURN_MISMATCH_RESULTS.md) and [CI evidence](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/52274641981).

Reproduce with:

```bash
python -m scripts.evaluate_model_mismatch --repeats 20 --samples 256 --seed 41000
```

## Evaluation

A rigorous policy comparison should use identical scenarios and random seeds, multiple independent repetitions, explicit failed-run reporting, calibration analysis, subsystem ablations, and failure-case inspection.

| Category | Measures |
|---|---|
| **Mission outcome** | completion, return home, alternate landing, emergency landing |
| **Energy safety** | battery depletion, reserve violation, remaining energy |
| **Efficiency** | mission progress, path length, early-return rate |
| **Decision quality** | switches, latency, warning lead time, false alarms, missed failures |
| **Probability quality** | Brier score, reliability curve, ECE, confidence intervals |
| **Robustness** | degradation across battery health, wind, payload, route, and model mismatch |

Aggregate reports should include run count, failed runs, mean, standard deviation, median, interquartile range, extrema, and justified confidence intervals.

## Implementation status

| Subsystem | Status | Interpretation |
|---|---:|---|
| Controlled mission simulator | **Implemented** | Synthetic outbound and RTH experiments |
| Gaussian battery SoC estimator | **Research prototype** | No electrochemical validation |
| Battery-health uncertainty | **Research prototype** | Repeated-mission identification pending |
| Constant, stochastic, and gust wind | **Implemented — simulation** | Controlled disturbances |
| Multirotor-inspired power model | **Research prototype** | Generic, not platform identified |
| 2.5D path-energy integration | **Research prototype** | Segment-wise energy and uncertainty |
| Monte Carlo safe-return estimation | **Implemented** | Includes finite-sample interval |
| Threshold and deterministic baselines | **Implemented** | Controlled comparators |
| Sequential multi-action policy | **Planned** | Full closed-loop decision process pending |
| Spatial wind belief | **Planned** | Needed for wind-aware route hypotheses |
| Probability calibration | **Planned** | Reliability and threshold diagnostics |
| ROS 2 / PX4 / Gazebo bridge | **Prototype / pending validation** | No flight evidence |
| Real-flight validation | **Required** | Mandatory before operational interpretation |
| Formal safety guarantee | **Not implemented** | Simulation probability is not certification |

## Reproducibility contract

Every research run should preserve:

```text
configuration · seed · Python and package versions · operating system
Git commit · timestamp · command · runtime · output paths · summary metrics
```

> **No numerical performance claim without an executable configuration and generated evidence.**

Generated data belong under `results/`. Public-facing figures belong under `assets/` only when their source and generation path are documented.

## Independent evaluation audit

A targeted code-level audit is documented in [docs/INDEPENDENT_EVIDENCE_AUDIT.md](docs/INDEPENDENT_EVIDENCE_AUDIT.md). The audit distinguishes implementation from empirical evidence, flags forecast/outcome calibration mismatches and common-random-number limitations, and recommends validation before research claims. Deadline-limited runs are now classified as incomplete rather than unsafe battery depletion; terminal-reason reporting remains future work. The audit does **not** claim that the complete test suite or multi-seed benchmarks have been independently executed.

## Evidence boundary

The RTH decision policy remains a **simulation-only research platform**. Offline real-flight telemetry supports a limited empirical energy-model evaluation; it does not establish real-world closed-loop RTH safety.

It does not claim:

- electrochemical battery fidelity;
- platform-identified aerodynamics;
- calibrated real-world safe-arrival probabilities;
- certified chance constraints;
- formal safety guarantees;
- hardware-in-the-loop or real-flight validation;
- flight or regulatory readiness.

Deployment on a physical aircraft requires platform identification, hardware-in-the-loop testing, independent validation, fault handling, operational risk assessment, regulatory compliance, and real-flight evidence.

## Research roadmap

1. Integrate battery belief into every simulator decision step.
2. Implement spatial-temporal wind fields and online wind-belief updates.
3. Compare direct, minimum-energy, wind-aware, and risk-aware return routes.
4. Implement sequential multi-action decision-making.
5. Separate policy utility from an independent safety supervisor.
6. Evaluate alternate landing sites when home is unsafe.
7. Add chance-constraint and probability-calibration experiments.
8. Run identical-seed baseline, ablation, and sensitivity studies.
9. Validate ROS 2/PX4/Gazebo integration before hardware experiments.

## Documentation

Detailed scientific assumptions and protocols are available in [`docs/`](docs/), including the mathematical formulation, battery and wind models, multirotor energy model, Monte Carlo estimator, evaluation protocol, experiments, reproducibility contract, and roadmap.

## Citation and license

Citation metadata is provided in [`CITATION.cff`](CITATION.cff). Released under the [MIT License](LICENSE).

---

<div align="center">

**RiskAwareUAV-RTH studies when returning home is safe—and when home is no longer the safest option.**

</div>

## Joint adaptive risk estimation — synthetic telemetry

A paired synthetic experiment compares five estimators across 1,000 scenarios per telemetry condition, using 1,024 Monte Carlo samples per forecast. The same reserve-sufficiency events are used in both conditions (event frequency 0.631).

| Estimator | Ideal Brier | Noisy Brier |
|---|---:|---:|
| Baseline | 0.28232 | 0.27682 |
| Battery | 0.24136 | 0.23325 |
| Energy | 0.24243 | 0.23817 |
| Wind | 0.16895 | 0.17092 |
| Joint | 0.02264 | 0.07578 |

Joint adaptation reduces Brier loss by 92.0% and 72.6%, respectively, relative to the baseline. This is a synthetic fixed-route energy-reserve forecast experiment, not evidence of closed-loop flight safety. The telemetry noise parameters are assumed rather than hardware-calibrated. Observer point estimates do not represent a calibrated joint posterior.

Reproduce: `python -m scripts.evaluate_adaptive_statistics`.
Evidence: [successful CI run](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/52278267732), [statistics artifact](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/52278267732/artifacts/18043550474).
