# Offline empirical Monte Carlo benchmark

Source: [CMU 12683453](https://doi.org/10.1184/R1/12683453). The empirical ratios are measured Wh divided by calibrated Wh for the 148 training segments. No new parameter tuning or flight trials. For the 47 previously inspected test segments, define hypothetical budget B = m × calibrated segment Wh, and label whether measured segment Wh is at most B. The exact empirical CDF serves as the numerical reference for the sampling experiment.

| Budget multiplier | Exact model probability | Observed frequency |
|---:|---:|---:|
| 0.90 | 0.00% | 1/47 (2.13%) |
| 0.95 | 12.84% | 9/47 (19.15%) |
| 1.00 | 54.05% | 26/47 (55.32%) |
| 1.05 | 89.86% | 46/47 (97.87%) |
| 1.10 | 100.00% | 47/47 (100.00%) |

## Sampling convergence

For each sample count, draw from the empirical training ratios with replacement for 32 seeds (1–32), reuse the draws across the five budgets, and compare estimated probabilities against the exact empirical probabilities. Report root mean square numerical error across budgets and seeds. A deterministic 32-bit LCG permits cross-language reproduction; it is not intended for operational use. The theoretical RMSE assumes independent uniform draws.

| Draws | Observed RMSE (probability points) | Theoretical RMSE (probability points) |
|---:|---:|---:|
| 128 | 2.532 | 2.656 |
| 512 | 1.325 | 1.328 |
| 2048 | 0.598 | 0.664 |
| 8192 | 0.370 | 0.332 |

This study uses measured consumption but hypothetical budgets, not measured remaining capacity, successful RTH events, or an online forecast. The finite distribution may return 0 or 1 without establishing zero risk. Reused test dates are exploratory and observations within dates may be dependent. The budget levels, sample sizes and seeds were analyst-selected. No controller changes.

Reproduce from repository root:

```bash
python scripts/evaluate_empirical_monte_carlo.py evidence/real_flight/cmu_12683453/flight_metrics.csv results/empirical_monte_carlo.json
```

Numerical evidence was calculated from the committed CSV with the equivalent JavaScript algorithm. The Python reproduction and unit tests await CI. This benchmark does not establish operational safety.
