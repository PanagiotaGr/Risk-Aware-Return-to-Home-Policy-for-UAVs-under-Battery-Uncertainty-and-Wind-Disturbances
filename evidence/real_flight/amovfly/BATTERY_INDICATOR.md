# AMOVFLY battery indicator consistency: date- and ID-disjoint pilot

Source: [AMOVFLY](https://github.com/YujiaoHu/AMOVFLY-Dataset/tree/67069ed00ddbebd62b71aa9bb1272415e9b15ff8), six UavG FAVS flights with 200 g nominal payload. Three consecutive named replicates of A10VarS4 on November 1, 2024 fit the model; three A40VarS6 replicates on November 4 evaluate it. Battery IDs 11, 13, 34 versus 27, 2, 23 are disjoint in this sample. Altitude and speed protocol differ, so date, battery and flight conditions are confounded. Convenience sample chosen before reading these six logs, not representative. Metadata and raw files pinned by Git blob hashes; no raw redistribution.

First through last sample at least 5 m above initial five-second median altitude; reject invalid numbers, voltage/current/indicator or selected time gaps over 2 s. This is an exploratory altitude heuristic, not verified flight-phase labels. Integrate current and voltage times current by trapezoidal rule. The logged battery_remain values lie in [0,1] despite percent documentation; interpret as fraction for this pilot. Fit observed start minus end indicator against integrated charge through origin on training only. This is retrospective, uses current throughout the observed segment, and is not a forecast of future discharge. Compare no-change persistence for context only, not a competitive full-discharge baseline.

Fit: 0.25778636 fraction/Ah. Later-date MAE: 12.20 percentage points (three flights). All three held-out drops are overestimated. Upward indicator steps occur in all six flights under nonnegative recorded discharge. This is consistent with noisy/load-dependent readings but does not identify the cause. The reciprocal slope is **not** a validated capacity, and no SoH or independent true SoC is established. Do not feed this exploratory slope into the default controller.

Numbers computed by JavaScript on complete pinned source CSVs retrieved via GitHub; Python source, unit tests and CI reproduction added, execution pending at authoring. No real-flight policy validation.

```bash
python -m scripts.evaluate_amovfly_battery_indicator --download
pytest -q tests/test_amovfly_battery_indicator.py
```
