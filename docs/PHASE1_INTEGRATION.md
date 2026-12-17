# Mission risk research: paired-disturbance audit

This branch adds an offline pairing audit. It checks unique policy rows and common truth-artifact hashes per scenario/seed. Existing CSVs without explicit truth hashes are intentionally unverified. A matching seed or hash is not proof of actual simulator consumption.

Next milestones:

1. Generate a frozen, time-indexed exogenous wind/disturbance scenario separate from estimator random draws; record the hash and consumption trace.
2. Integrate the audit with the benchmark export only after each policy actually consumes the same exogenous truth.
3. Record per-decision forecasts with destination, route, reserve convention and matched eventual outcome; evaluate calibration on the same defined event.
4. Compare fixed, deterministic and risk-aware policies on paired truth across multiple seeds, including incomplete and emergency outcomes.
5. Export model-conditional energy assessment and interval with source time and destination for offline planning replay. No heuristic score is a probability.
6. Re-run strict native PX4 recovery, including negative cases, before making hardware claims.

This is not a new experiment or a change to any live controller.

## Frozen wind implementation

The optional benchmark flag `--frozen-wind` now generates a time-indexed Gaussian
wind truth once per scenario and seed, independent of policy RNG. Each of the
three simulator integration loops uses the shared sequence for energy drain.
The benchmark saves canonical JSON under `truth/<sha256>.json` and exports the
hash and consumed prefix length. This verifies implementation-level time-indexed
wind pairing; it does not yet pair independent battery or spatial truth or
establish empirical calibration. Old runs without the option remain unverified.

The wind truth is a synthetic independent-per-step perturbation of the configured
mean/gust; it is not measured wind. The policy sees its configured belief, not
future draws. No changes to PX4 or physical-flight control are made here.
