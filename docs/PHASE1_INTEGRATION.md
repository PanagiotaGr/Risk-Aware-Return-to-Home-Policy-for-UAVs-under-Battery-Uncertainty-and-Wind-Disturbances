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
