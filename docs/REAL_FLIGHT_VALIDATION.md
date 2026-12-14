# Real flight validation — CMU dataset 12683453

**Executed offline on the user-supplied official archive.** This is an empirical
segment-energy comparison, not validation of the RTH decision policy.

Dataset DOI: https://doi.org/10.1184/R1/12683453
Paper DOI: https://doi.org/10.1038/s41597-021-00930-x

Use the full downloaded outer ZIP (containing flights.csv and parameters.csv),
not the inner flights.zip. The earlier validate_real_flight_energy.py adapter is
a prototype and does not match the inner ZIP's missing metadata fields. The
new entry point is:

```bash
python scripts/validate_cmu_dataset.py data/raw/12683453.zip results/real_flight
```

Archive SHA-256: `5079d4719d108277fc6a9c6c1fa5f3bf5f2218767dcee154feb89bf4163de405`.
Local execution: Python 3.13.5, NumPy 2.3.5. The repository script preserves
the executed algorithm, with formatting, an explicit minimum-date check and
a Python-3.10-compatible streaming hash. The uploaded archive is not committed.

## Selection and methodology

- 257,896 rows, 209 records, 196 route R1–R7 records; 13 ground/hover records excluded.
- Segment is first through last sample at least 10 m above median altitude
  in first 5 s; this is a heuristic, not verified takeoff/landing labels.
- Flight 278 excluded for a segment gap above 2 s. 195 eligible segments,
  164,276 samples, 24,641.67 s total segment duration.
- CSV discharge current is predominantly positive in flight; small negative
  readings exist in the full logs. The selected segments contain zero negative
  readings, so clipping made no difference.
- Trapezoidal integration of V * I, divided by 3600.
- Generic existing power equation evaluated at recorded sensor-relative
  airspeed with payload and zero climb rate. Base mass 3.68 kg from paper;
  four 13-inch propellers assumed from nominal DJI 1345s specification,
  total area 0.3425342559 m2; actual fitted hardware geometry not confirmed.
- Date-disjoint chronological split: 148 train flights (13 dates), 47 held-out
  flights (four dates: 2019-07-24, 2019-08-05, 2019-09-19, 2019-10-24).
- Scale fit on training only: sum(measured Wh) / sum(baseline Wh).
  Scale = 1.371795150316837. Training residual SD = 0.7207080659171484 Wh.

## Observed held-out metrics

| Model | MAE (Wh) | RMSE (Wh) | Bias predicted minus measured (Wh) |
| --- | ---: | ---: | ---: |
| Generic baseline | 5.055649 | 5.277352 | -5.055649 |
| Scaled baseline | 0.574163 | 0.793947 | 0.151544 |

Relative MAE reduction: 88.643%. Observed measured segment energy summed
across all 195 segments: 3577.559100 Wh.

## Evidence boundary

The analysis uses contemporaneous logged relative airspeed, not future wind
forecasts, and a selected segment, not a complete mission. The scalar is
not automatically installed in the simulator or controller. The split and
segment thresholds are analyst choices and require sensitivity studies.
No independent external platform, usable-capacity/SoC ground truth, RTH
counterfactual outcomes, closed-loop safety or certification are established.
The train residual SD is not a calibrated RTH probability or a validated
uncertainty distribution. The original simulation evidence remains separate.
