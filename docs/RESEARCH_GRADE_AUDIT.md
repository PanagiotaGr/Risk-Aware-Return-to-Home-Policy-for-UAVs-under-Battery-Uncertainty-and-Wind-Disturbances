# Research-grade technical audit

## Scope and evidence boundary

This audit treats the repository as a simulation-only research platform. None of the changes below constitute flight validation, certification, an electrochemical battery model, or a formal safety guarantee. The implemented probability estimates are conditional on the assumed battery, energy and wind models.

## Executive assessment

The repository has a credible research structure: explicit uncertainty, reproducible stochastic simulation, multiple policy baselines, calibration utilities, statistical summaries, controlled scenario configurations and a documented evidence boundary. Its strongest current contribution is the replacement of a fixed battery-percentage trigger with a probability-of-safe-arrival decision variable that depends on distance, wind and uncertain available energy.

The most important remaining scientific limitation is model validity rather than software mechanics. The energy model is intentionally low order, the battery model is not electrochemical or platform identified, and the wind process is not yet a validated spatial-temporal atmospheric model. Therefore numerical safe-arrival probabilities should be interpreted as model-conditional simulation quantities, not calibrated real-world probabilities.

## Priority A — correctness and safety-critical modelling

### A1. Finite-sample risk interval

**Module:** `risk_rth/uncertainty/monte_carlo.py`

The previous normal/Wald interval is unreliable close to 0 and 1, exactly where safety policies often operate. It has been replaced with a Wilson score interval. The safe-arrival event is evaluated as `E_required <= E_available`, matching the mathematical chance-event statement.

**Tests:** deterministic probability-one case, interval bounds and seeded reproducibility.

### A2. Shared uncertainty for destination comparison

**Modules:** `risk_rth/uncertainty/monte_carlo.py`, `risk_rth/planning/destination_selection.py`

Home and alternate landing sites should not be compared using unrelated random draws. `estimate_destinations` now evaluates all candidate destinations with common wind and available-energy samples. This is a common-random-numbers design that reduces comparison noise and preserves the shared uncertain mission state.

The selector uses the lower confidence bound as the conservative ranking quantity, then the point estimate, then expected energy demand.

### A3. Physical parameter validation

**Modules:** `risk_rth/models/battery.py`, `risk_rth/models/energy.py`, `risk_rth/models/wind.py`

Invalid negative uncertainty, non-positive capacity, invalid health, invalid reserve, negative time and sub-unity safety factors are rejected explicitly. SoC drainage is bounded and negative energy consumption is rejected.

### A4. Decision chattering

**Module:** `risk_rth/planning/sequential_policy.py`

A two-threshold hysteresis guard has been added. It supports a lower threshold for entering return mode, a higher threshold for leaving it, a minimum dwell period and an irreversible-return option.

### A5. Emergency fallback

**Module:** `risk_rth/planning/sequential_policy.py`

Emergency and abort actions must remain selectable after normal reserve/chance constraints have already become infeasible. The fallback now explicitly preserves recovery actions rather than assigning all infeasible actions the same `-inf` score.

## Priority B — scientific validity and experimental methodology

1. Use identical scenario seeds for policy comparisons and preserve paired observations.
2. Report run count, failed runs, mean, standard deviation, median, IQR and confidence intervals.
3. For binary outcomes use binomial intervals rather than only normal approximations.
4. Report calibration with Brier score, reliability bins, ECE and maximum calibration error.
5. Add bootstrap confidence intervals and permutation/Wilcoxon paired tests before making comparative performance claims.
6. Treat statistical significance and practical effect size as separate quantities.
7. Preserve configuration, seed, Python/package versions, OS, Git revision, timestamp, command, runtime and output paths for every reported experiment.

## Priority C — algorithmic research roadmap

### C1. Belief-aware sequential control

The existing `SequentialRiskPolicy` is a useful scaffold but is not yet a solved POMDP or risk-sensitive MPC controller. The next research milestone should integrate action evaluation into the closed-loop simulator and compare it against the current threshold baselines under common scenarios.

A defensible near-term formulation is chance-constrained receding-horizon control:

- maximize mission progress minus energy/time penalties;
- constrain safe-recovery probability to exceed a configured threshold;
- include home and alternate landing sites in the recovery set;
- use CVaR or a tail-energy penalty when mean probability alone hides severe low-probability outcomes.

### C2. Battery belief

The scalar Gaussian estimator is transparent and appropriate for controlled simulation studies, but it assumes a simplified observation/process structure and first-order independent uncertainty propagation for SoC, health and capacity. Future work should explicitly model covariance between these quantities. EKF/UKF approaches are suitable for smooth nonlinear equivalent-circuit models; particle filtering becomes attractive with non-Gaussian degradation, multimodal health uncertainty or hard nonlinearities.

### C3. Wind belief

The current constant/Gaussian/gust models are appropriate for controlled ablations but not atmospheric fidelity. The next wind layer should support temporal correlation and spatial structure. Dryden or von Karman turbulence can be used for standardized stochastic disturbance studies, while spatial Gaussian processes or gridded forecast fields are more suitable for route-dependent wind uncertainty. Forecast bias and online wind-belief updates should be evaluated separately.

### C4. Energy model

The low-order `EnergyModel` is useful for fast controlled Monte Carlo experiments but should not be conflated with the richer multirotor power model. A future integration should use air-relative velocity, vertical motion, payload and component power consistently along each path segment. Platform identification from measured current/voltage/thrust/velocity data is required before real-world energy claims.

## Priority D — software architecture

1. Keep the research model layer (`risk_rth`) distinct from legacy/demo/ROS code paths.
2. Avoid adding a second implementation of the same risk equation in experimental scripts; route experiments through the library API.
3. Keep random generators explicit and injectable. Do not create hidden global RNG state inside policy evaluation.
4. Prefer dataclasses for model parameters and immutable result records.
5. Validate configuration at load time and reject unknown or physically invalid values.
6. Keep unit suffixes in variable names (`_wh`, `_mps`, `_s`, `_m`) until a formal units library is introduced.

## Priority E — documentation and publication readiness

Every public result should identify whether it is implemented evidence, a modelling assumption, a hypothesis, or planned work. Avoid wording such as “safe UAV” or “guaranteed return”; use “estimated safe-arrival probability under the simulation model”.

A supportable contribution statement at the current stage is:

> A reproducible simulation framework for comparing deterministic and probabilistic UAV return-to-safety policies under uncertain battery state and wind, with model-conditional Monte Carlo safe-arrival estimation, calibration diagnostics, and sequential multi-action research scaffolding.

A stronger paper contribution would require closed-loop evaluation of the sequential policy, calibrated probability studies, common-random-number policy comparisons, statistically justified repetitions, subsystem ablations and model-mismatch stress tests.

## Required benchmark matrix

At minimum, run nominal, headwind, tailwind, crosswind, gust, high wind variance, high/low battery uncertainty and long-distance scenarios. Extend with battery degradation, payload variation, model mismatch and combined battery-wind uncertainty. All policies must see identical scenario seeds.

## Core metrics

Mission outcome: completion, RTH, alternate landing, emergency landing.

Energy safety: depletion, reserve violation, remaining energy.

Efficiency: progress, path length, early return.

Decision quality: switches, latency, warning lead time, false returns, missed unsafe events.

Probability quality: Brier score, reliability curve, ECE, maximum calibration error and finite-sample intervals.

## Implemented in this audit branch

- Wilson interval for Monte Carlo safe-arrival estimates.
- Common-random-number multi-destination risk evaluation.
- Risk-aware alternate-destination selector.
- Battery, energy and wind parameter validation.
- SoC/energy physical-invariant guards.
- Two-threshold return hysteresis and dwell-time guard.
- Emergency recovery fallback handling.
- Reproducibility and physical-invariant tests.

## Next major research milestone

Integrate `RiskAwareDestinationSelector` and `SequentialRiskPolicy` into the closed-loop simulator so every decision epoch evaluates `CONTINUE`, direct RTH and alternate landing using the same battery/wind belief samples. Then benchmark that controller against fixed-threshold, distance, deterministic-energy and probability-threshold baselines with common seeds and calibration analysis.
