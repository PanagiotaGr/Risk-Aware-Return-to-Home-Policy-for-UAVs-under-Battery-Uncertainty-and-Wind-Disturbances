# Training-date deletion robustness

Source: [CMU 12683453](https://doi.org/10.1184/R1/12683453). Refit the scalar sum(measured)/sum(baseline) and nearest-rank 5th/95th percentiles of measured/calibrated ratios on 148 training segments, then repeat after removing each of the 13 training dates. Evaluate all fits on the same 47 later-date segments, with no tuning on those segments. This is a deletion sensitivity analysis, not leave-one-date-out cross-validation or a confidence interval.

| Metric | Full fit | Minimum deletion fit | Maximum deletion fit |
|---|---:|---:|---:|
| scale | 1.371795 | 1.366301 | 1.378802 |
| mae | 0.574163 | 0.572331 | 0.581549 |
| rmse | 0.793947 | 0.784075 | 0.817560 |
| coverage | 0.851064 | 0.808511 | 0.851064 |

| Test date | Flights | MAE Wh | RMSE Wh | Covered |
|---|---:|---:|---:|---:|
| 2019-07-24 | 16 | 0.5367 | 0.6954 | 15/16 |
| 2019-08-05 | 21 | 0.2836 | 0.3639 | 21/21 |
| 2019-09-19 | 6 | 1.5451 | 1.6272 | 3/6 |
| 2019-10-24 | 4 | 0.7931 | 0.8977 | 1/4 |

Point errors are comparatively stable to deleting one training day, but the central interval undercovers and test-date performance differs. Date effects are not attributed causally to wind or battery health. The same test set has been inspected repeatedly and four test dates are insufficient for strong population-level claims. The removal strategy and equal flight coverage weighting are analyst choices. No operational policy changes.

Reproduce from repository root:

```bash
python scripts/evaluate_empirical_energy_robustness.py evidence/real_flight/cmu_12683453/flight_metrics.csv results/empirical_energy_robustness.json
```

The numerical report was computed using the equivalent JavaScript algorithm from the committed CSV. Python reproduction and tests await CI.
