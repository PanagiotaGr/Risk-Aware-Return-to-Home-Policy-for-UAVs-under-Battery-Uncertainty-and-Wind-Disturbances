# Empirical segment-energy distribution

Use the 148 equally weighted measured/calibrated energy ratios from training dates as a discrete distribution. For each of the 47 previously held-out segments, scale that distribution by its existing calibrated energy estimate. No new parameter tuning on the test set. Exact finite-distribution scoring avoids Monte Carlo sampling error.

| Central nominal coverage | Covered test segments | Observed coverage |
|---:|---:|---:|
| 50% | 30/47 | 63.83% |
| 80% | 38/47 | 80.85% |
| 90% | 40/47 | 85.11% |
| 95% | 41/47 | 87.23% |

Mean continuous ranked probability score (CRPS): 0.429766 Wh. Deterministic point-mass reference CRPS (= MAE): 0.574163 Wh.

The 90th, 95th and 99th empirical upper quantiles each covered 46/47 observed segments. This is not a guarantee of 99% reliability; only 47 test segments and four dates are represented, the upper tail is bounded by the sample, and the same test set has been inspected in previous exploratory stages. A new independent test set is required for confirmatory evaluation. The empirical distribution concerns retrospective segment-energy error given measured airspeed; it does not identify future wind, remaining capacity or real RTH safety. No operational control changes.

Reproduce:

```bash
python scripts/evaluate_empirical_energy_distribution.py evidence/real_flight/cmu_12683453/flight_metrics.csv results/empirical_energy_distribution.json
```

Numerical evidence computed directly from the committed CSV using the equivalent JavaScript algorithm; the new Python script and tests await CI. Central and upper levels and uniform flight weighting are analyst choices. Do not equate the discrete distribution with a validated flight safety probability.
