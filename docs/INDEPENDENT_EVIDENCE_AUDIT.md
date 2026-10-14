# Independent code-level audit: evaluation validity and next steps

Status: **code inspection and targeted patch only**. No CPU benchmark was executed as part of this audit. This document is not a publication-readiness certification.

## What already exists

- `MissionSimulator2D.run_supervised` executes a subset of sequential supervisor decisions: CONTINUE, REDUCE_SPEED, HOLD, direct RTH, alternate landing and a stylized EMERGENCY_LAND terminal action.
- `scripts/run_policy_benchmark.py` runs five policy names (fixed threshold, distance, deterministic energy, risk-aware MC, sequential supervisor) on matching scenario/seed identifiers.
- `risk_rth/evaluation/calibration.py` implements Brier score, reliability bins and ECE; their availability does not imply valid calibrated empirical probabilities.
- Closed-loop alternate destination selection exists through `run_risk_aware_recovery`.
- Existing tests cover selected supervisor and recovery behaviors.

## Correctness issue addressed in this branch

All three simulator modes previously set `unsafe_failure=True` when the configured time horizon elapsed, including cases where substantial charge remained. Time-limited incomplete missions are now marked `success=False, unsafe_failure=False`. A regression test covers each mode. This avoids falsely inflating the unsafe battery-depletion rate.

**Remaining schema gap:** a separate termination-reason field is still needed (target reached, successful recovery, emergency landing, depleted battery, deadline exceeded, numerical failure). Until then `success=False, unsafe_failure=False` includes multiple distinct outcomes. Do not label every non-successful trial as battery failure.

## High-priority scientific validity problems

1. **Calibration event mismatch.** `last_pre_return_probability` picks the final finite `p_safe` from the trajectory. `TrialRecord.success` denotes mission or recovery success under the executed policy, not necessarily the specific event 'safe arrival from the forecasted decision state with reserve intact'. Brier/ECE calculated directly from these two fields cannot establish calibration of `P_safe`. Store explicit per-decision forecast records with timestamps, destination, policy action, estimated reserve, and a clearly matched realized event; otherwise label the analysis as an exploratory association only.
2. **Paired seeds are not automatically paired disturbances.** Reinitializing each simulator with the same seed does not guarantee common ground-truth disturbances if competing policies consume different numbers of RNG draws. Separate a pre-generated exogenous truth scenario from each policy's independent estimator RNG. Then verify identical truth-field signatures across policy arms.
3. **Policy action-space asymmetry.** `run_supervised` supports only some members of `MissionAction`. Wind-aware reroute, climb, descend, and energy-optimal RTH are not physically executed by that simulator. Do not claim evaluation of the full enum as an implemented flight controller.
4. **Model-conditional risk.** Safe-return probabilities depend on simplified battery and wind models. Test policy/truth model mismatch and do not interpret finite-sample Wilson intervals as guarantees of physical safety.
5. **Competing objectives.** A policy can avoid depletion by terminating the mission early. Report distance/mission progress, early returns, emergency terminations and terminal SoC alongside unsafe failures.

## Recommended CPU-only experiment sequence

1. Run `ruff check .`, `black --check .`, `pytest -q` and preserve full logs. Do not assert that they pass without running them.
2. Start with nominal, gust, headwind, crosswind, high battery uncertainty and long-distance YAML scenarios; run 100 paired seeds each as a smoke benchmark, then choose final sample size using interval precision. Record all run outcomes.
3. Add paired wind and battery-trajectory truth generation independent from policy RNG and check truth equivalence by scenario+seed.
4. Add explicit terminal reasons to results and CSV exports; distinguish censored timeout, emergency landing, safe alternate landing, unsafe depletion.
5. Design one-step, fixed-decision-state calibration experiments with matched safe-return outcomes *before* evaluating policy-dependent, intervention-confounded trajectories.
6. Create separate prediction/truth configurations for biased wind, degraded true capacity, and non-Gaussian gust stress tests.
7. Run policy and subsystem ablations with matched truth seeds, CIs, failure counts and effect sizes; rerun statistics after checking data integrity.
8. Reconcile README implementation claims against the actual code paths and generated evidence, not roadmap language.

## Audit limitations

The changes in this branch have not been independently executed against the full environment. The inspected repository is simulation-only. No operational UAV, hardware-in-the-loop, PX4 integration, airworthiness or certified safety conclusion follows from this audit.

## Follow-up changes in this PR

- `SimulationResult.termination_reason` is now populated by all three `MissionSimulator2D` execution paths with `completed`, `energy_depleted`, `timeout`, or `emergency_landing`, subject to the intentionally simplified terminal semantics of the simulator. `TrialRecord` exports this field for later analysis. Older externally generated CSVs may lack the column and are counted as `unrecorded` by the analysis script.
- The analysis script publishes termination counts and labels its terminal-success versus predicted-probability diagnostics as **exploratory association**, explicitly *not* calibrated safe-return probabilities.
- Regression tests assert timeout classification and CSV export.
- This is a code-level patch; **the entire test suite and benchmarks have not yet been independently executed**. No claim of tested performance follows.
