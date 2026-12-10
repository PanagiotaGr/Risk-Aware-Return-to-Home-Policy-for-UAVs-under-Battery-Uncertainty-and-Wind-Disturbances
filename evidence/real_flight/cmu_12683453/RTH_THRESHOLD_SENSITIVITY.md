# Offline RTH probability threshold sensitivity

Source: [CMU 12683453](https://doi.org/10.1184/R1/12683453), committed flight_metrics.csv. Fit the same empirical energy ratios on the 148 training segments, evaluate the 47 previously inspected test segments against 21 hypothetical budget multipliers (0.90 to 1.10 inclusive, step 0.01). Use the exact empirical CDF rather than Monte Carlo draws to isolate threshold effects from sampling error. Trigger the risk-aware decision rule if the exact sufficiency probability is below tau. The deterministic comparison triggers below a budget multiplier of 1.

| Rule | Triggers | Continue with shortfall | Trigger with sufficient segment energy |
|---|---:|---:|---:|
| Deterministic | 470 | 58 | 82 |
| tau=0.50 | 470 | 58 | 82 |
| tau=0.70 | 564 | 21 | 139 |
| tau=0.80 | 658 | 6 | 218 |
| tau=0.90 | 752 | 2 | 308 |
| tau=0.95 | 799 | 1 | 354 |
| tau=0.97 | 799 | 1 | 354 |
| tau=0.99 | 799 | 1 | 354 |

The 987 scenarios reuse 47 flights; they are dependent and not 987 independent trials. The one remaining shortfall at tau 0.95, 0.97 and 0.99 is exposed by the finer budget grid (1.07) despite zero shortfalls on the earlier five-budget grid. The empirical CDF at 1.07 is 147/148, so all three rules continue; 46/47 observed segments fit that budget. Finite support and reused test data prevent certification or confirmation of a reliable operational threshold. These scenarios use hypothetical budgets and retrospective energy estimates, not actual RTH outcomes or remaining battery energy. No default-policy or controller changes.

The budget grid and thresholds are exploratory analyst choices. Do not select a threshold on this test set and present it as independently validated. Reproduction:

```bash
python scripts/evaluate_rth_threshold_sensitivity.py evidence/real_flight/cmu_12683453/flight_metrics.csv results/rth_threshold_sensitivity.json
```

Numerical evidence was calculated with the equivalent JavaScript algorithm from the committed CSV; Python execution and reproduction tests await CI.
