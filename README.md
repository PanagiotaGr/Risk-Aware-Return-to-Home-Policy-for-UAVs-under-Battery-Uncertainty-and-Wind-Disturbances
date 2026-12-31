# Risk-Aware Return-to-Home Policy for UAVs

[![Research CI](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/research-ci.yml/badge.svg)](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/workflows/research-ci.yml)
[![Python](https://img.shields.io/badge/Python-%3E%3D3.10-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](CITATION.cff)

Research software for evaluating return-to-home (RTH) decisions for energy-constrained unmanned aerial vehicles under uncertain battery state and wind disturbances.

<video controls muted loop playsinline width="100%">
  <source src="https://raw.githubusercontent.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs/main/assets/readme/px4_x500_return_home.mp4" type="video/mp4">
  Your browser does not support embedded video. [Watch the latest PX4 x500 RTH video](assets/readme/px4_x500_return_home.mp4).
</video>

<p align="center"><em>Latest PX4 x500 return-to-home demonstration.</em></p>

> **Research scope.** This repository is a simulation and evaluation platform. It is not flight-certified software and does not provide a formal safety guarantee.

## Overview

A fixed battery-percentage trigger is often insufficient for RTH decisions. The energy required to return depends on distance, wind, vehicle parameters, reserve policy, and uncertainty in the battery estimate.

This project studies whether a UAV should continue its mission or return home by comparing deterministic baselines with a probabilistic policy that estimates the probability of safe return using Monte Carlo sampling.

The core research question is:

> How should an autonomous UAV decide whether to continue a mission or return home when battery state, usable energy, and future wind disturbances are uncertain?

## Main contributions

The repository provides:

- a configurable 2D mission simulator with outbound and return phases;
- battery state-of-charge and usable-energy models;
- deterministic, stochastic, and gust wind models;
- a multirotor-inspired energy and path-energy model;
- Monte Carlo estimation of safe-return probability;
- YAML-driven, seeded experiments;
- policy metrics, plots, calibration utilities, and ablation studies;
- optional ROS 2, Gazebo, and PX4 integration paths;
- offline analysis of selected real-flight telemetry datasets.

## Method

At each decision step, the simulator estimates the energy required to reach home and compares it with uncertain available energy:

\`P_safe = Pr(E_required + E_reserve <= E_available | observations)\`

The risk-aware policy samples plausible battery and wind states, estimates \`P_safe\`, and triggers RTH when the estimate falls below a configurable threshold \`tau\`.

This allows the decision to account jointly for:

- distance from home;
- estimated battery state and uncertainty;
- usable battery capacity;
- wind direction, magnitude, variance, and gusts;
- the selected reserve margin.

The current models are deliberately transparent and suitable for controlled research experiments. They are not platform-identified aerodynamic or electrochemical battery models.

## Implemented policies

The core Python package supports the following policies:

| Policy | Decision rule |
| --- | --- |
| \`fixed_battery_threshold\` | Return when estimated SoC falls below a fixed threshold. |
| \`distance_based_rth\` | Return when distance from home exceeds a configured limit. |
| \`deterministic_energy_estimate\` | Compare nominal return energy with nominal available energy. |
| \`risk_aware_mc\` | Return when the Monte Carlo safe-return probability falls below \`tau\`. |

Additional adaptive, battery-health, wind-replay, and closed-loop evaluation workflows are available under \`scripts/\`, \`experiments/\`, and \`evidence/\`.

## Repository structure

\`\`\`text
risk_rth/                 Core Python models, estimator, planner, simulator, and evaluation code
configs/experiments/      Reproducible YAML experiment configurations
experiments/              Standalone policy, ablation, battery-aging, and wind studies
scripts/                  Experiment runners, analysis tools, and ROS/PX4/Gazebo utilities
tests/                    Unit, integration, and research-invariant tests
docs/                     Mathematical formulation, protocols, architecture, and limitations
evidence/                 Generated reports and documented offline validation evidence
assets/readme/            Figures and media used in the documentation
src/                      ROS 2 packages for simulation and integration experiments
\`\`\`

## Installation

The dependency-light research path requires Python 3.10 or newer.

\`\`\`bash
git clone https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances.git
cd Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances

python -m venv .venv
source .venv/bin/activate

python -m pip install --upgrade pip
python -m pip install -e ".[dev]"
\`\`\`

On Windows, activate the environment with:

\`\`\`powershell
.venv\Scripts\activate
\`\`\`

## Verify the installation

Run the formatting, lint, and test checks from the repository root:

\`\`\`bash
ruff check .
black --check .
pytest -q
\`\`\`

## Run one controlled experiment

\`\`\`bash
python scripts/run_experiment.py \
  --config configs/experiments/nominal.yaml \
  --output-dir results/controlled
\`\`\`

The runner writes metrics and representative figures under a scenario-specific directory, including:

- \`metrics.csv\`;
- trajectory plots;
- battery SoC plots;
- estimated safe-return probability;
- wind time series.

## Run the configured experiment suite

\`\`\`bash
python scripts/run_all_experiments.py \
  --output-dir results/controlled
\`\`\`

The default suite covers nominal conditions, battery uncertainty, headwind, tailwind, crosswind, gusts, wind variance, long-distance missions, and alternative risk thresholds.

## Run the standalone evaluation studies

The legacy-compatible experiment scripts provide larger policy comparisons and ablations:

\`\`\`bash
python experiments/run_monte_carlo_experiments.py \
  --trials 200 \
  --mc-samples 500

python experiments/run_ablation_studies.py \
  --trials 200

python experiments/run_battery_aging_study.py \
  --trials 200

python experiments/run_wind_gust_study.py \
  --trials 200
\`\`\`

Generated CSV files and figures are written to \`results/\` or the output directory selected by each script.

## Optional ROS 2, Gazebo, and PX4 paths

The repository also contains simulation-only integration workflows.

### PX4 simulation

\`\`\`bash
scripts/px4/setup.sh
scripts/px4/fly.sh headwind_return gui:=true
\`\`\`

### Native ROS 2 / Gazebo simulation

\`\`\`bash
scripts/gazebo/build.sh
source install/setup.bash
ros2 launch uav_gazebo rth.launch.py scenario:=headwind_return gui:=true
\`\`\`

### ROS 2 / PX4 / Gazebo SITL

The SITL path targets ROS 2 Jazzy, PX4 v1.17.0, matching \`px4_msgs\`, Micro XRCE-DDS Agent, and PX4 Gazebo \`gz_x500\`.

\`\`\`bash
INSTALL_SYSTEM_DEPS=1 scripts/sitl/prepare_dependencies.sh
scripts/sitl/build_ros2.sh
TIMEOUT_S=150 scripts/sitl/verify_scenario.sh high_risk
\`\`\`

See [RUNNING.md](RUNNING.md), [docs/GAZEBO_SIMULATION.md](docs/GAZEBO_SIMULATION.md), and [docs/ros2_px4_gazebo.md](docs/ros2_px4_gazebo.md) for prerequisites and validation criteria.

A successful SITL run is integration evidence only. It is not real-flight validation.

## Evaluation metrics

The evaluation utilities report metrics such as:

- mission completion and RTH trigger rate;
- safe-return and failure rate;
- early-return rate;
- remaining battery and energy margin;
- policy switches and warning lead time;
- Monte Carlo calibration and confidence intervals;
- sensitivity to wind, battery uncertainty, reserve, and sample count.

For publication-quality comparisons, use identical configurations and seeds across policies, report failed runs explicitly, and preserve the generated evidence together with the software revision.

## Reproducibility

A research result should preserve:

\`\`\`text
configuration
random seed
Git revision
Python and package versions
operating system
command line
runtime
output paths
summary metrics
\`\`\`

The repository uses YAML configuration files under \`configs/experiments/\` and stores generated outputs under \`results/\`. Public figures under \`assets/\` should have a documented source or generation script.

## Evidence and limitations

The repository includes:

- synthetic simulation experiments for controlled policy comparison;
- offline energy-model analyses using documented real-flight telemetry;
- ROS 2, Gazebo, and PX4 integration experiments;
- reports and machine-readable evidence under \`evidence/\`.

These materials do **not** establish:

- a calibrated real-world safe-arrival probability;
- electrochemical battery-model fidelity;
- platform-identified aerodynamic performance;
- a formal chance-constrained safety guarantee;
- hardware-in-the-loop or operational flight readiness;
- regulatory compliance or certification.

Before deployment on a physical aircraft, the models and policy would require platform identification, hardware-in-the-loop testing, independent validation, fault handling, operational risk assessment, regulatory review, and real-flight testing.

## Documentation

Start with:

- [Research overview](docs/RESEARCH_OVERVIEW.md)
- [Mathematical formulation](docs/MATHEMATICAL_FORMULATION.md)
- [Running guide](RUNNING.md)
- [Experimental protocol](docs/EXPERIMENTAL_PROTOCOL.md)
- [Evaluation protocol](docs/EVALUATION_PROTOCOL.md)
- [Monte Carlo risk estimation](docs/MONTE_CARLO_RISK_ESTIMATION.md)
- [Battery model](docs/BATTERY_MODEL.md)
- [Wind model](docs/WIND_MODEL.md)
- [Multirotor energy model](docs/MULTIROTOR_ENERGY_MODEL.md)
- [Reproducibility protocol](docs/REPRODUCIBILITY_PROTOCOL.md)
- [Independent evidence audit](docs/INDEPENDENT_EVIDENCE_AUDIT.md)
- [Greek documentation](README_EL.md)

## Citation

Citation metadata is available in [CITATION.cff](CITATION.cff). If you use this repository in academic work, please cite the project using that file.

## License

This project is released under the MIT license. See the metadata in [pyproject.toml](pyproject.toml) and [CITATION.cff](CITATION.cff).
