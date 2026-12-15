<div align="center">

# RiskAwareUAV-RTH

### Risk-aware return-to-home for energy-constrained UAVs

**Probabilistic decision-making under battery uncertainty and wind disturbances**

[![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![Research CI](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/research-ci.yml/badge.svg)](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/research-ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)](docs/ros2_px4_gazebo.md)
[![PX4](https://img.shields.io/badge/PX4-SITL-4C9F70)](docs/ros2_px4_gazebo.md)
[![Scope](https://img.shields.io/badge/Scope-research%20prototype-orange)](#limitations-and-roadmap)

<img src="assets/readme/risk_aware_uav_return_map.svg" alt="Conceptual risk-aware UAV return decision map" width="100%">

[Research](#research-motivation) · [Results](#experimental-evidence) · [Simulation](#robotics-and-simulation) · [Method](#method-and-architecture) · [Quick start](#quick-start) · [Documentation](#documentation)

</div>

---

## Research motivation

**When should an autonomous UAV stop pursuing its mission and return to safety?**

A fixed battery-percentage threshold cannot account for remaining distance, wind direction, uncertainty in battery state, capacity degradation or route-dependent energy demand. In some situations, home may no longer be the most energy-feasible recovery destination.

RiskAwareUAV-RTH investigates return-to-home (RTH) as a probabilistic decision problem. It combines energy prediction, uncertainty-aware estimation, Monte Carlo risk assessment and recovery decision logic in a reproducible Python research environment, with a ROS 2 / PX4 / Gazebo integration prototype.

**Research scope:** controlled numerical simulation, offline evaluation using external physical-flight datasets, and selected software-in-the-loop (SITL) experiments. The complete risk-aware controller has not been validated on a physical aircraft.

## Key contributions

- **Uncertainty-aware estimation:** battery state of charge (SoC), usable capacity, battery health and stochastic wind disturbances.
- **Energy prediction:** lightweight wind-dependent return-energy model for controlled experiments, plus multirotor-inspired power decomposition and 2.5D path-energy models for research extensions.
- **Probabilistic recovery:** Monte Carlo safe-arrival estimates with Wilson confidence intervals; direct-return and alternate-destination selection in controlled simulation.
- **Comparative evaluation:** battery-threshold, distance-based, deterministic-energy and Monte Carlo policies, with a sequential-supervisor prototype executing a subset of mission actions.
- **Robotics integration:** ROS 2 telemetry and visualization, PX4 SITL, Gazebo RGB-D perception experiments, and synthetic voxel-route execution.
- **Empirical evaluation:** recorded flight telemetry, chronological held-out energy-model assessment and verified ROS 2 replay of a physical-flight log.

## Experimental evidence

The following results come from distinct experiments. They should not be combined into a single claim of autonomous flight safety.

| Experiment | Recorded result | Evidence scope |
|---|---:|---|
| CMU held-out energy prediction | **5.056 → 0.574 Wh MAE** | Offline physical-flight segment-energy estimation |
| CMU dataset | **195 eligible segments** | 148 training / 47 later-date test segments |
| AMOVFLY ROS 2 replay | **2,486 / 2,486 samples** | Exact ordered transport of recorded data at 20× playback |
| PX4 route execution | **0.138 m** final horizontal target error | One successful synthetic-map SITL fixture |
| Offline voxel benchmark | **90 synthetic cases** | Graph/route-model assessment, not flight evidence |

### 1. Energy prediction on measured flight data

<img src="evidence/real_flight/cmu_12683453/heldout_energy.svg" alt="Held-out measured energy versus baseline and calibrated model predictions" width="100%">

The external [CMU DJI Matrice 100 dataset](https://doi.org/10.1184/R1/12683453) provides measured flight telemetry. A scalar correction fitted exclusively on the training partition was evaluated on 47 later-date segments.

| Held-out metric | Baseline | Calibrated |
|---|---:|---:|
| Mean absolute error (MAE) | 5.056 Wh | **0.574 Wh** |
| Root mean squared error (RMSE) | 5.277 Wh | **0.794 Wh** |

This corresponds to an **88.6% relative reduction in MAE** in this specific held-out experiment. It does not establish improved RTH success, calibrated safe-return probabilities, or transfer to other aircraft.

[Data paper](https://doi.org/10.1038/s41597-021-00930-x) · [Method and archive hash](docs/REAL_FLIGHT_VALIDATION.md) · [Numerical report](evidence/real_flight/cmu_12683453/report.json) · [Derived segment data and additional analyses](evidence/real_flight/cmu_12683453/)

### 2. Physical-flight telemetry and ROS 2 replay

<img src="assets/readme/amovfly_recorded_flight.svg" alt="Recorded AMOVFLY flight position, altitude, battery indicator, integrated energy and relative airflow" width="100%">

A hash-checked [AMOVFLY flight log](https://github.com/YujiaoHu/AMOVFLY-Dataset/blob/67069ed00ddbebd62b71aa9bb1272415e9b15ff8/FAVS/FAVS/UavG_P200A40VarS6_2.csv) contains 2,486 selected samples spanning 511.590 s, with 38.256 Wh integrated from measured voltage and current. An independent ROS 2 subscriber verified every published sample in exact order and with exact numerical contents.

The logged battery indicator is not independently calibrated SoC; sensor-relative airflow is not an ambient wind vector. This is recorded-data replay, not live aircraft control or SLAM pose estimation.

[Verified ROS 2 run](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/49343643249) · [Replay report](evidence/real_flight/amovfly/ros2_replay_verified.json) · [Replay implementation](scripts/ros_measured_replay.py)

<details>
<summary><strong>Additional empirical and offline experiments</strong></summary>

The repository also includes measured-wind directional replay, battery-indicator analysis, empirical energy uncertainty and forecast experiments. The directional replay uses measured wind magnitudes, hypothetical wind directions and a simulated battery budget; its 72 trials are counterfactual, not observed physical recovery outcomes.

<img src="assets/readme/measured_wind_demo.svg" alt="Offline measured-wind replay using simulated energy and distance histories" width="90%">

[AMOVFLY evidence index](evidence/real_flight/amovfly/) · [Directional replay](evidence/real_flight/amovfly/DIRECTIONAL_WIND_REPLAY.md) · [Replay animation](assets/readme/measured_wind_demo.gif) · [CMU analyses](evidence/real_flight/cmu_12683453/) · [Offline voxel benchmark](evidence/voxel_navigation/offline_summary.json)

Original external raw archives are not included. Use the linked primary datasets and documented preprocessing; raw AMOVFLY CSVs are not redistributed without confirmed permission.

</details>

## Robotics and simulation

**ROS 2 Jazzy · PX4 SITL · Gazebo Harmonic · RTAB-Map · RViz2**

### Verified simulated return-route execution

<img src="assets/readme/px4_route_verified.svg" alt="Recorded PX4 SITL outbound, return and landing trajectory" width="100%">

The aircraft completed a 15-cell OFFBOARD return route in a controlled synthetic-map fixture and disarmed near the target. The 476 recorded positions establish a final horizontal error of **0.138 m relative to the fixture's home-cell center** (0.25, 0.25 m). The fixture reported no virtual forbidden-cell violation.

The known-free map and recovery trigger were supplied by the fixture. This is evidence of route execution, not of physical obstacle avoidance, airborne SLAM-guided flight or autonomous native risk-triggered RTH. A native PX4 ULog was archived with a verified header and SHA-256; a full ULog parse was not validated.

[Successful runtime](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/49358481176) · [Telemetry summary and provenance](evidence/sitl_diagnostics/route_49358481176.json)

### Gazebo flight recordings and SLAM

<!-- ROS2_MEDIA_START -->
**Combined aircraft RTH + SLAM recording:** awaiting a successful strict simulated mission and media review. The following diagnostic flight and camera-laboratory recordings document actual simulator experiments, not successful combined RTH.
<!-- ROS2_MEDIA_END -->

[![Actual Gazebo diagnostic aircraft flight and telemetry dashboard](assets/readme/px4_flight_dashboard.png)](assets/readme/px4_flight_dashboard.mp4)

[Watch Full-HD diagnostic flight (MP4)](assets/readme/px4_flight_dashboard.mp4) · [Original flight excerpt (MP4)](assets/readme/px4_diagnostic_flight.mp4) · [Video provenance](assets/readme/px4_flight_dashboard_manifest.json)

The diagnostic run achieved takeoff and outbound movement (10.050 m maximum recorded altitude and 240.388 m maximum horizontal distance from the integration origin). PX4 acknowledged emergency landing, but native near-home RTL and airborne SLAM validation failed. The dashboard overlays a static telemetry summary, not frame-synchronized measurements.

| Integration experiment | Status |
|---|---|
| Synthetic-map PX4 route fixture | Passed — controlled return execution |
| Gazebo RGB-D / RTAB-Map camera laboratory | Passed — moving camera, not an aircraft |
| PX4 diagnostic aircraft flight | Takeoff and outbound flight observed; strict return failed |
| Combined native risk-triggered RTH and airborne SLAM | Not demonstrated |

[Failed flight report](evidence/sitl_diagnostics/flight_49354838521.json) · [Original recording artifact](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/49354838521#artifacts) · [SLAM and navigation documentation](docs/ROS2_SLAM_NAVIGATION.md)

<details>
<summary><strong>RGB-D mapping laboratory recording</strong></summary>

![Actual Gazebo RGB-D laboratory and RTAB-Map visualization](assets/readme/gazebo_slam_lab.gif)

The moving-camera fixture recorded 299 RGB images, 246 depth images and a point cloud of up to 1,686 points, with 0.944 m observed odometry displacement. It is not a drone flight or an evaluation of airborne localization accuracy.

[Full laboratory video](assets/readme/gazebo_slam_lab.mp4) · [Runtime probe](assets/readme/gazebo_slam_lab_probe.json) · [Capture manifest](assets/readme/gazebo_slam_lab_manifest.json) · [CI run](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/49331279047)

</details>

## Method and architecture

The research framework estimates the probability of satisfying an energy budget for a candidate route or destination. In conceptual form, with reserve represented explicitly:

```math
P_{\mathrm{safe}}(\pi \mid b_t)
= P\left(E_{\mathrm{required}}(\pi,w,\theta_E)+E_{\mathrm{reserve}}
\leq E_{\mathrm{available}} \mid b_t\right)
```

Here, $b_t$ represents uncertain battery and environmental state; $\pi$ is the candidate route. In the lightweight simulator, the available-energy model already accounts for the battery reserve.

Monte Carlo sampling approximates this probability:

```math
\widehat P_{\mathrm{safe}}(\pi)
= \frac{1}{N}\sum_{i=1}^{N}
\mathbf{1}\left[E_{\mathrm{required}}^{(i)}+E_{\mathrm{reserve}}
\leq E_{\mathrm{available}}^{(i)}\right].
```

Wilson intervals quantify finite-sample uncertainty conditional on the specified models; they do not capture all structural model error or certify physical safety. The controlled Monte Carlo policy uses a configurable probability threshold; the recovery-destination prototype also supports a lower-confidence-bound criterion.

```mermaid
flowchart TD
    A["Battery observations / SoC"] --> B["Battery belief and usable energy"]
    C["Wind and disturbances"] --> D["Wind uncertainty"]
    E["Position and candidate destinations"] --> F["Route-energy prediction"]
    B --> G["Monte Carlo safe-arrival assessment"]
    D --> G
    F --> G
    G --> H["Risk-aware policy / mission supervisor"]
    H --> I["Continue or recovery action"]
    I --> J["Controlled simulator / SITL integration"]
    J --> E
    J --> K["Telemetry, metrics and visualization"]
```

*Conceptual architecture: not every research component is connected in every executable experiment.*

| Component | Implementation / scientific notes |
|---|---|
| Battery-state estimation | [Estimator](risk_rth/estimation/battery_state.py) · [Battery model](docs/BATTERY_MODEL.md) |
| Energy and wind | [Energy model](risk_rth/models/energy.py) · [Multirotor extension](docs/MULTIROTOR_ENERGY_MODEL.md) · [Wind model](docs/WIND_MODEL.md) |
| Monte Carlo risk | [Estimator](risk_rth/uncertainty/monte_carlo.py) · [Mathematical formulation](docs/MATHEMATICAL_FORMULATION.md) |
| Policy and recovery | [Planning code](risk_rth/planning/) · [Closed-loop recovery](docs/CLOSED_LOOP_RECOVERY.md) |
| Robotics | [ROS packages](src/) · [SITL scripts](scripts/sitl/) · [Integration guide](docs/ros2_px4_gazebo.md) |

## Quick start

### Python research simulator

Requires Python 3.10 or later. From a terminal:

```bash
git clone https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances.git
cd Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances
python -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e '.[dev]'
```

Run the nominal YAML experiment (20 trials; base seed 7; 512 Monte Carlo samples per configured estimate):

```bash
python scripts/run_experiment.py \
  --config configs/experiments/nominal.yaml \
  --output-dir results/verification
```

The nominal experiment writes `results/verification/nominal/metrics.csv` and representative trajectory, battery, safe-return probability and wind plots.

```bash
# Controlled scenario suite
python scripts/run_all_experiments.py --output-dir results/verification/suite

# Software checks
ruff check .
black --check .
pytest -q
```

[Experiment configurations](configs/experiments/) · [Evaluation protocol](docs/EVALUATION_PROTOCOL.md) · [Research CI](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/research-ci.yml)

### ROS 2 / PX4 / Gazebo (simulation only)

For Ubuntu 24.04 with ROS 2 Jazzy installed, use a dedicated simulator host/domain without connected physical aircraft:

```bash
bash scripts/sitl/local_sitl.sh check
bash scripts/sitl/local_sitl.sh setup
bash scripts/sitl/local_sitl.sh verify high_risk
# Optional GUI
bash scripts/sitl/local_sitl.sh gui high_risk
```

The strict native-return verifier is a target validation procedure, not a guarantee of success. Keep failed-run logs and inspect actual recorded telemetry. See the [installation and integration guide](docs/ros2_px4_gazebo.md) and [SITL workflow](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/ros2-px4-sitl-ci.yml).

<details>
<summary><strong>Reproduce the external-data analyses and ROS 2 replay</strong></summary>

Download the official CMU archive from [the dataset DOI](https://doi.org/10.1184/R1/12683453) before running:

```bash
python scripts/validate_cmu_dataset.py data/raw/12683453.zip results/real_flight
python -m scripts.replay_measured_wind --download
python -m scripts.evaluate_amovfly_battery_indicator --download
```

With ROS 2 Jazzy sourced, use two terminals on the same isolated ROS domain:

```bash
# Terminal 1
export ROS_DOMAIN_ID=43
python -m scripts.ros_measured_replay summary --download
python -m scripts.ros_measured_replay verify
```

```bash
# Terminal 2
export ROS_DOMAIN_ID=43
python -m scripts.ros_measured_replay publish
```

In RViz2, select fixed frame `amovfly_logged_local` and add a Path display for `/uav/measured_replay/recorded_path` with Transient Local durability. The replay topics are not flight-control inputs.

</details>

## Repository structure

```text
risk_rth/          Core models, uncertainty estimation, policies and simulation
risk_rth_platform/ Additional research platform components
configs/           Experiment configuration files
scripts/           Experiment runners, analysis and SITL utilities
src/               ROS 2 packages, integration and visualization
sim/               Simulation and media utilities
tests/             Python tests
evidence/          Derived experimental results and provenance
assets/            Figures and recorded demonstration media
docs/              Scientific methods, protocols and integration guides
paper/             Research manuscript materials
```

## Evaluation and reproducibility

Policy comparisons should report mission completion, recovery destination, battery depletion and reserve violations, mission progress, early returns, decision latency and probability reliability. Preserve configurations, random seeds, software versions, Git revisions, commands and complete outputs, including failures.

Matching seed identifiers alone does not ensure identical disturbances across policies. Probability calibration additionally requires matched forecasts and realized outcomes. See the [independent code-level audit](docs/INDEPENDENT_EVIDENCE_AUDIT.md) and [reproducibility protocol](docs/REPRODUCIBILITY_PROTOCOL.md).

## Limitations and roadmap

| Area | Current scope / next milestone |
|---|---|
| Battery and energy models | Simplified research models; platform identification and uncertainty validation remain necessary |
| Decision policy | Controlled return and recovery; full sequential action space and physically meaningful rerouting remain research objectives |
| Probability calibration | Model-conditional estimates; matched outcome calibration and independent truth scenarios needed |
| Mapping and recovery | Successful synthetic-map route fixture; combined native risk-triggered recovery and airborne SLAM remain unverified |
| Hardware and safety | No physical closed-loop controller validation, HIL evidence or formal safety certification |

Next priorities: matched multi-seed policy comparisons and ablations, probability calibration under model mismatch, spatial-temporal wind belief, independent perception and map-frame validation, and successful end-to-end SITL recovery before hardware experiments.

**This software is a research prototype, not an operational flight-safety system.** Offline physical-flight data and simulator evidence are explicitly distinct. No airworthiness, real-world collision safety, certified chance constraints or regulatory readiness is claimed.

[Research roadmap](docs/ROADMAP.md) · [Evaluation audit](docs/INDEPENDENT_EVIDENCE_AUDIT.md)

## Documentation

| Topic | Resource |
|---|---|
| Research overview and theory | [Overview](docs/RESEARCH_OVERVIEW.md) · [Mathematical framework](docs/MATHEMATICAL_FORMULATION.md) |
| Experimental design | [Experiments](docs/EXPERIMENTS.md) · [Evaluation protocol](docs/EVALUATION_PROTOCOL.md) |
| Measured data | [Empirical validation](docs/REAL_FLIGHT_VALIDATION.md) · [Evidence directory](evidence/) |
| Robotics | [ROS 2 / PX4 / Gazebo](docs/ros2_px4_gazebo.md) · [SLAM and navigation](docs/ROS2_SLAM_NAVIGATION.md) |
| Greek documentation | [Ελληνικό README](README_EL.md) · [Οδηγίες εγκατάστασης](docs/INSTALLATION_EL.md) |

[Previous detailed README (historical snapshot)](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/blob/31a99a6884ae8526ef10916c7dbbce7cedfcfa27/README.md) contains additional historical runtime notes and media provenance; its status statements reflect that revision.

## Citation and author

**Panagiota Grosdouli** · [GitHub](https://github.com/PanagiotaGr)

If you use this research framework, please cite the project using [CITATION.cff](CITATION.cff). The package and citation metadata declare MIT; a standalone license text is not currently present in the repository root. External datasets retain their own terms.

---

<div align="center">

**RiskAwareUAV-RTH — studying when returning home is energy-feasible, and when home may no longer be the safest reachable option.**

</div>
