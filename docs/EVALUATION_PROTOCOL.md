# Scientific Evaluation Protocol

This protocol defines how simulation evidence should be generated and interpreted. It does not claim real-world validity, flight readiness, or certification.

## Primary hypotheses

**H1 — Safety:** Under identical scenario and random-seed pairs, the risk-aware policy reduces unsafe battery-depletion outcomes relative to a fixed-SoC baseline.

**H2 — Utility preservation:** Any safety improvement is evaluated jointly with mission progress and early-return rate, so a policy is not judged superior merely because it always returns immediately.

**H3 — Calibration:** Predicted safe-arrival probabilities agree with empirical safe-arrival frequencies within stated uncertainty and scenario strata.

## Experimental unit and pairing

One experimental unit is a unique `(scenario, seed, policy)` trial. Competing policies must be evaluated on identical scenario definitions and seed sets. Comparisons should therefore be paired by `(scenario, seed)` whenever the simulator exposes the same disturbance realization to all policies.

Do not silently discard failed executions. Record configuration errors, runtime failures, and numerical failures separately from mission outcomes.

## Required baseline suite

At minimum, compare:

1. fixed battery threshold;
2. distance-based return;
3. deterministic energy-margin return;
4. Monte Carlo risk-aware return using the point estimate;
5. home-only Monte Carlo return using the Wilson lower confidence bound;
6. nearest-alternate contingency with the same lower-bound trigger;
7. risk-aware multi-destination recovery.

An oracle may be used only as a non-deployable upper bound and must be labelled accordingly.

## Primary outcomes

The primary safety outcome is unsafe failure rate. Report a Wilson 95% interval for each policy and the paired difference between the candidate and baseline.

The primary utility outcomes are mission distance completed and early-return rate. Also report remaining SoC, RTH trigger time when available, and mission success rate.

No policy should be described as better based on one outcome alone. Safety, conservatism, and mission utility form a multi-objective trade-off.

## Probability calibration

Calibration requires one probability forecast associated with a clearly defined future binary event. A recommended event is:

> Starting at the decision state, the aircraft reaches the selected safe destination without violating the energy reserve.

Store the forecast before the outcome is realized. Do not use a probability produced after the policy has already committed to return unless the event definition explicitly matches that decision state.

Report:

- Brier score;
- reliability bins and a reliability diagram;
- Expected Calibration Error;
- Maximum Calibration Error;
- sample count per bin;
- calibration stratified by wind regime, battery health, route length, and model mismatch.

ECE depends on binning and must not be interpreted alone.

## Ablations

Run controlled ablations that remove one component at a time:

- battery-state uncertainty;
- usable-capacity or battery-health uncertainty;
- wind uncertainty;
- reserve-energy term;
- Monte Carlo uncertainty, replacing it with a deterministic estimate;
- lower-confidence-bound decision logic, when implemented.

All other configurations and seeds must remain fixed.

## Sensitivity analysis

Vary at least:

- Monte Carlo sample count;
- safe-arrival threshold;
- reserve energy;
- SoC observation uncertainty;
- wind variance and forecast bias;
- battery health;
- payload or power-model safety factor;
- route length.

Present safety–utility curves rather than selecting a threshold after inspecting only the best result.

## Model-mismatch evaluation

The simulator truth model should differ from the policy prediction model. Useful mismatches include biased wind forecasts, non-Gaussian gusts, capacity degradation, voltage sag, payload error, drivetrain-efficiency error, and aerodynamic coefficient error.

Results obtained when truth and prediction use identical models should be labelled in-distribution simulation results, not robustness evidence.

## Repetition count and reporting

Choose the repetition count using a pre-specified precision or power target. As a practical starting point, use at least hundreds of paired trials per major scenario family, then report achieved confidence-interval width. Do not present an arbitrary large run count as evidence of physical validity.

Every aggregate should preserve:

- run count and failed-run count;
- mean, sample standard deviation, median, interquartile range, minimum, and maximum for continuous metrics;
- rate and Wilson interval for binary outcomes;
- scenario and seed identifiers;
- exact configuration, command, Git revision, environment, and output path.

## Machine-readable trial format

`scripts/analyze_policy_results.py` accepts a long-form CSV with columns:

```text
scenario,seed,policy,success,unsafe_failure,early_return,remaining_soc,distance_completed_m,predicted_safe_probability
```

The probability field may be empty for non-probabilistic baselines. The analyzer produces `evaluation_report.json` with per-policy summaries, calibration diagnostics, and paired candidate-versus-baseline differences.

## Interpretation boundary

Simulation confidence intervals quantify sampling variability under the configured simulator. They do not account for unmodelled physics, software faults, sensor failures, regulatory constraints, or distribution shift. External validation requires software-in-the-loop, hardware-in-the-loop, platform identification, and controlled flight evidence.
