# Empirical segment-energy uncertainty

Source: the committed CMU flight_metrics.csv, 148 training and 47 later-date test records. No new flight experiments.

Fit nearest-rank empirical 5th and 95th percentiles of measured Wh / calibrated Wh on training flights only. The existing scalar correction was already trained on these same flights. This is a descriptive prediction interval, not split-conformal calibration or a coverage guarantee.

| Metric | Value |
|---|---:|
| Lower multiplier | 0.933794 |
| Upper multiplier | 1.060635 |
| Training coverage | 134/148 (90.54%) |
| Test coverage | 40/47 (85.11%) |
| Test observations above upper endpoint | 1/47 |
| Test observations below lower endpoint | 6/47 |

| Held-out date | Covered / total |
|---|---:|
| 2019-07-24 | 15/16 |
| 2019-08-05 | 21/21 |
| 2019-09-19 | 3/6 |
| 2019-10-24 | 1/4 |

The nominal 90% interval undercovers held-out flights; marked date variation warns against assuming independent identically distributed errors. Do not tune the bounds on the held-out set and claim independent validation. The use of observed airspeed and selected flight segments remains retrospective. These results do not identify ambient wind, battery health, or safe RTH probability. No change to policy or onboard controls.

Reproduce from repository root:

```bash
python scripts/evaluate_empirical_energy_uncertainty.py evidence/real_flight/cmu_12683453/flight_metrics.csv results/empirical_energy_uncertainty.json
```

The JSON evidence was calculated from the committed CSV using the same nearest-rank algorithm in JavaScript; Python reproduction and CI remain to be verified.
