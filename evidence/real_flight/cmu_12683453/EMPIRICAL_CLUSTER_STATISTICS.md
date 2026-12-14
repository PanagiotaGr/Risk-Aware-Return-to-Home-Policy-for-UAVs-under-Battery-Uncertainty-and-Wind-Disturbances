# Exploratory paired date-cluster score analysis

Source: [CMU 12683453](https://doi.org/10.1184/R1/12683453), committed segment CSV. Refit the scalar and residual distribution on 148 training flights. On the 47 previously inspected test flights, compute paired absolute-error reduction (baseline minus calibrated point) and CRPS reduction (calibrated point minus empirical distribution). Positive values favor the later model. Aggregate by the four test dates.

| Date | Flights | Mean absolute-error reduction Wh | Mean CRPS reduction Wh |
|---|---:|---:|---:|
| 2019-07-24 | 16 | 5.026072 | 0.133584 |
| 2019-08-05 | 21 | 4.925682 | 0.027709 |
| 2019-09-19 | 6 | 3.121190 | 0.512132 |
| 2019-10-24 | 4 | 2.011564 | 0.248653 |

| Metric | Flight-weighted reduction Wh | Day-weighted reduction Wh | Descriptive 95% bootstrap percentile range Wh | Two-sided sign-flip p |
|---|---:|---:|---:|---:|
| mae | 4.481487 | 3.771127 | 2.677339 to 4.969094 | 0.125 |
| crps | 0.144396 | 0.230519 | 0.049152 to 0.406740 | 0.125 |

Enumerate all 4^4 ordered date-cluster resamples with replacement; keep all flights within each sampled date, recompute the flight-weighted mean and take nearest-rank 2.5/97.5 percentiles. Enumerate all 2^4 signs of paired date-level summed gains; two-sided statistic is absolute summed gain. The sign-flip test requires independent sign-symmetric date-level differences under the null, which is not established by this dataset. Its minimum attainable two-sided p is 0.125. The bootstrap range is descriptive, not a reliable population confidence interval: four clusters are too few, temporal dependence is possible, and training-model uncertainty is not propagated. Neither comparison is significant at 0.05 under the stated test. Previously inspected test data make this exploratory rather than confirmatory; no multiple-testing or generalization claims. Date clustering, score comparisons and resampling scheme were analyst-selected. No real RTH safety inference.

Reproduce:

```bash
python -m scripts.evaluate_empirical_cluster_statistics evidence/real_flight/cmu_12683453/flight_metrics.csv results/empirical_cluster_statistics.json
```

Numerical evidence was computed from the committed CSV with the equivalent JavaScript algorithm; Python reproduction and tests await CI.
