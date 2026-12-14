# Directional measured-wind replay

Source: [AMOVFLY absolute-wind recordings](https://github.com/YujiaoHu/AMOVFLY-Dataset/tree/67069ed00ddbebd62b71aa9bb1272415e9b15ff8/wind). Two pinned files, 514 distinct consecutive sample identifiers after deduplication. No raw telemetry redistributed. First record per repeated identifier retained, timestamps normalized, zero-order hold on a 1 s grid. Four nonoverlapping 120 s windows; 24 paired scenarios and 72 simulated runs.

The existing CMU training-only scalar and nominal geometry from `scripts/validate_cmu_dataset.py` define the power curve. Simulate a straight level 480 m outbound target at fixed 8 m/s ground speed, one-second steps, synthetic initial budgets 10/14/18 Wh and 1 Wh arrival reserve. Two hypothetical aligned wind orientations per window; recorded angle is deliberately not used pending frame/sign validation. Actual consumption changes with simulated direction via air-relative speed. This is cross-platform environmental transfer, not platform-identified dynamics. No takeoff or landing energy, drag tracking, sensor noise, or battery-health model. No real aircraft.

Compare fixed 30% trigger, calm deterministic energy margin, and causal wind persistence energy margin. Return is committed; margin includes one more outbound step and estimated return plus reserve. The policy sees current wind only; future data are used for simulated execution, not decisions. All scenarios and parameters are exploratory analyst choices.

| Policy | Returned with reserve | Reserve violations | Depleted | Mean outbound m |
|---|---:|---:|---:|---:|
| threshold | 6/24 | 2 | 16 | 455.33 |
| calm_margin | 15/24 | 8 | 1 | 366.00 |
| wind_margin | 21/24 | 3 | 0 | 363.00 |

Numerical results were computed using an equivalent JavaScript loop on the actual source CSVs retrieved at the pinned revision. Python real-data reproduction and CI are pending at authoring. Four windows from two recordings are not independent flights; no statistical significance or calibrated risk probability claimed. No closed-loop physical or SITL validation.

Reproduce:

```bash
python -m scripts.replay_measured_wind --download
pytest -q tests/test_measured_wind_replay.py
```

Next: validate wind direction conventions, identify platform-specific power and battery parameters, then feed synchronized disturbance traces into a validated SITL environment. Compare against frozen probabilistic policy only after the truth and controller-belief models are separated.
