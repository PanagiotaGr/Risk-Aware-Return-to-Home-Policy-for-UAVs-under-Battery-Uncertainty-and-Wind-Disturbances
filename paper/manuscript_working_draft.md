# Risk-Calibrated Return-to-Safety for UAVs under Joint Battery and Wind Uncertainty

**Working manuscript — numerical claims intentionally withheld until the frozen benchmark is executed**

## Abstract

See `paper/abstract.md`. The final abstract must be rewritten after the primary outcome table is frozen.

## 1. Introduction

Battery-limited autonomous flight requires more than a fixed state-of-charge threshold. The energy required to reach safety depends on the aircraft's current location, wind relative to the recovery direction, battery health and usable capacity, uncertainty in state estimation, and the geometry of available landing sites. A policy that always assumes that home is the correct recovery destination may also be unnecessarily conservative or unsafe when a closer or energetically more favorable alternate site exists.

Recent literature has separately addressed UAV energy-risk estimation, online battery prediction, wind-aware routing, chance-constrained planning, and contingency landing. These advances make a generic claim of “battery- and wind-aware return-to-home” insufficient as a research contribution. The question studied here is narrower: **can a closed-loop controller maintain useful and calibrated estimates of return-to-safety feasibility while choosing among multiple recovery destinations when its battery, wind, and energy models are imperfect?**

This work treats safe recovery as a probabilistic destination-feasibility problem. At each decision epoch the controller samples a shared uncertain mission state and estimates the probability that the energy required for each recovery destination does not exceed the usable energy available after reserve. Candidate destinations use common random numbers, allowing their probabilities to be compared under the same sampled battery/wind realization. A Wilson lower confidence bound provides a finite-sample conservative decision quantity. A sequential supervisor can continue the mission or transition to executable recovery actions.

A second design principle is the explicit separation of **simulator truth** from **controller belief**. Many simulation studies inadvertently give the controller the same model that generates the environment. Such matched-model experiments are useful for verification but do not establish robustness. Here, battery capacity and health, wind mean and variance, gust assumptions, and energy-model coefficients can differ between truth and belief. This enables direct measurement of both outcome degradation and probability miscalibration.

The intended contributions are:

1. a multi-destination return-to-safety formulation that evaluates home and alternate landing sites under shared battery/wind uncertainty;
2. conservative destination selection using model-conditional safe-arrival probability and a finite-sample lower confidence bound;
3. a benchmark architecture that separates truth from belief and introduces controlled battery, wind, and energy-model mismatch;
4. a paired comparison against fixed-SoC, distance, deterministic-energy, probabilistic home-only, and nearest-alternate baselines;
5. calibration evaluation of safe-arrival probabilities together with conventional safety and mission-utility outcomes.

These contributions are evaluated in simulation. They do not constitute flight certification, formal safety guarantees, or real-world probability calibration.

## 2. Related Work

### 2.1 UAV energy-risk assessment

Prior work has used learned energy models, Monte Carlo sampling, and tail-risk measures such as CVaR to quantify multirotor energy risk. Therefore, neither Monte Carlo energy-risk estimation nor CVaR is treated as novel in this work. The relevant distinction is how uncertainty estimates are used for **closed-loop contingency decisions across multiple safe destinations**.

### 2.2 Online mission feasibility and contingency landing

Recent mission-feasibility approaches combine route-dependent power or battery-voltage prediction with continuous in-flight reassessment. Particularly close work demonstrates diversion to a predefined emergency landing site when predicted voltage violates a threshold. This motivates an explicit nearest-alternate baseline. The present study asks whether selecting an alternate by **probabilistic recoverability under shared uncertainty** adds value beyond geometric proximity.

### 2.3 Wind-aware and robust planning

Wind-aware route planning, dynamic urban wind-field planning, and chance-constrained UAV trajectory optimization are active research areas. The present work does not propose a new wind-field planner. Instead, wind uncertainty is treated as one component of the recoverability belief and one source of truth-versus-belief mismatch.

### 2.4 Battery state and energy prediction

Recent UAV battery research includes nonlinear Kalman filtering, learning-assisted state estimation, hybrid physics/data-driven energy prediction, and online updating of voltage models. These methods can replace the simplified battery model used in the current controlled simulator. The paper's methodological question concerns decision robustness to belief error rather than claiming a new electrochemical estimator.

### 2.5 Calibration and safety-critical decisions under imperfect predictions

Calibration and conformal decision methods have been proposed for safety-critical autonomous systems. This work adopts the narrower empirical question of whether Monte Carlo safe-arrival probabilities remain calibrated when the controller belief differs from simulator truth. Distribution-free guarantees are outside the current scope.

A detailed paper-by-paper matrix and DOI list is maintained in `docs/LITERATURE_REVIEW_2026.md`.

## 3. Problem Formulation

Let the recovery set at decision time (t) be

[
\mathcal{D}_t = \{d_H,d_1,\ldots,d_M\},
]

where (d_H) is home and the remaining elements are alternate landing sites.

For destination (d), safe arrival is the event

[
A_d =
\{E_{\mathrm{req}}(x_t,d,W) \le E_{\mathrm{avail}}(B_t)\}.
]

The controller maintains a belief over uncertain battery and wind quantities and estimates

[
p_d(t)=P(A_d\mid b_t,\theta^{\mathrm{belief}}).
]

Simulator outcomes are generated using (	heta^{\mathrm{truth}}), which may intentionally differ from the belief parameters.

The controller must select an action that balances mission utility and recoverability while respecting a configured risk threshold. The study is multi-objective: a controller is not considered preferable simply because it returns immediately and eliminates mission exposure.

## 4. Method

### 4.1 Shared Monte Carlo destination assessment

At every decision epoch, (N) shared samples of available battery energy and wind are drawn. Each candidate destination is evaluated against these same samples:

[
\widehat p_d
=
\frac{1}{N}
\sum_{i=1}^{N}
\mathbf{1}
[E^{(i)}_{\mathrm{req},d}\le E^{(i)}_{\mathrm{avail}}].
]

Common random numbers preserve the shared uncertain state and reduce Monte Carlo noise when comparing destinations.

### 4.2 Finite-sample conservative criterion

For each Bernoulli estimate, a Wilson score interval is computed. Let (L_d) denote the lower endpoint. The conservative feasibility criterion is

[
L_d \ge \tau.
]

The interval captures sampling uncertainty in the Monte Carlo estimate; it does not correct structural model error.

### 4.3 Risk-aware destination selection

Among candidates satisfying the configured feasibility threshold, the implemented selector prefers, in order:

1. larger (L_d);
2. larger (widehat p_d);
3. lower predicted required energy.

If no normal recovery candidate satisfies the threshold, the least-risk candidate remains available while the supervisor retains emergency fallback logic.

### 4.4 Nearest-alternate baseline

To isolate the contribution of probabilistic destination ranking, a separate baseline uses the same home-feasibility trigger but selects the geometrically nearest alternate landing site. This comparison distinguishes **having contingencies** from **reasoning probabilistically about contingencies**.

### 4.5 Sequential supervisor

The current simulator can execute mission continuation, reduced speed, hold, direct return home, alternate landing, and emergency landing. Actions requiring altitude-dependent dynamics or full wind-aware path optimization are excluded from the main claims until corresponding dynamics are implemented.

### 4.6 Truth-versus-belief mismatch

The simulator accepts independent truth and belief models for battery, wind, and energy. The planned mismatch families include:

- optimistic battery capacity;
- optimistic battery health;
- underestimated SoC uncertainty;
- biased wind mean;
- underestimated wind variance;
- unmodelled gusts;
- energy-cost coefficient error;
- joint optimistic mismatch.

## 5. Experimental Design

### 5.1 Baselines

The canonical policy suite is:

1. fixed SoC threshold;
2. distance-based RTH;
3. deterministic energy-margin RTH;
4. probabilistic home-only RTH;
5. nearest-alternate contingency;
6. risk-aware multi-destination recovery;
7. sequential risk supervisor.

### 5.2 Pairing

One experimental unit is ((scenario,seed,policy)). All policies use the same scenario and seed set. Results are paired by ((scenario,seed)).

### 5.3 Primary outcomes

**Safety:** unsafe depletion, successful recovery, reserve violation where available.

**Utility:** mission completion/progress, distance completed, early-return rate, remaining SoC, trigger timing.

**Calibration:** Brier score, reliability bins, ECE, MCE.

### 5.4 Ablations

The frozen experiment plan includes:

- no battery uncertainty;
- no wind uncertainty;
- no alternate sites;
- point estimate versus Wilson lower bound;
- common versus independent destination samples;
- hysteresis ablation;
- Monte Carlo sample-count sensitivity;
- individual and joint model mismatch.

### 5.5 Statistical reporting

Binary rates use Wilson intervals. Policy differences should report paired effect sizes with bootstrap confidence intervals. A paired permutation or Wilcoxon test may be reported as secondary evidence. Practical effect size and statistical uncertainty are reported separately.

## 6. Results

**Not yet populated.**

No numerical result should be added manually. Tables and figures must be generated from frozen machine-readable benchmark artifacts.

Planned result blocks:

- **R1:** matched-model policy comparison;
- **R2:** nearest-alternate versus risk-aware destination selection;
- **R3:** calibration under matched and mismatched models;
- **R4:** individual mismatch-family robustness;
- **R5:** joint mismatch;
- **R6:** sequential-supervisor safety–utility trade-off;
- **R7:** ablations and sensitivity.

## 7. Discussion

The discussion should distinguish three different uncertainties:

1. stochastic uncertainty represented inside the belief;
2. finite Monte Carlo estimation uncertainty;
3. structural model error between belief and truth.

A controller can have a narrow Monte Carlo confidence interval and still be badly miscalibrated under structural mismatch. This distinction is central to the paper.

The final discussion must also quantify the cost of conservatism. A policy that reduces unsafe outcomes by returning immediately is not operationally useful without reporting lost mission progress and early-return rate.

## 8. Limitations

Current limitations include:

- simulation-only validation;
- low-order canonical battery/wind/energy models;
- no platform identification;
- no hardware-in-the-loop or real-flight evidence;
- no formal chance-constraint guarantee;
- no distribution-free calibration guarantee;
- simplified 2D recovery trajectories;
- incomplete physical modeling of hold and altitude-dependent actions.

The repository contains a richer multirotor-inspired energy module, but it must be validated before it can support real-aircraft claims.

## 9. Conclusion

**To be written only after the results are frozen.**

The conclusion must state measured findings, not intended contributions.

## Reproducibility statement

All final tables should be traceable to:

- exact YAML configuration;
- scenario and seed;
- Git revision;
- Python/package environment;
- command line;
- raw trial CSV;
- analysis artifact;
- figure-generation script.

The canonical experiment and analysis entry points are `scripts/run_policy_benchmark.py` and `scripts/analyze_policy_results.py`.
