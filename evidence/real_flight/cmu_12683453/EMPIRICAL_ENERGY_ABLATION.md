# Offline staged energy-model ablation

Source: [CMU 12683453](https://doi.org/10.1184/R1/12683453), committed segment CSV. Fit the existing scalar correction and empirical residual ratios on the 148 training flights. Use 47 previously inspected test flights and the same hypothetical energy budgets (90–110% of the full calibrated point estimate, 1% step) across all three model variants. The point models are degenerate probability distributions; all three use the exact CDF and tau=0.95. This isolates staged changes in predictive representation without introducing sampling noise or changing the comparison budgets.

| Model | CRPS Wh | Brier | Triggers | Continue with shortfall | Trigger with sufficient energy |
|---|---:|---:|---:|---:|---:|
| uncalibrated_point | 5.055649 | 0.451874 | 0 | 446 | 0 |
| calibrated_point | 0.574163 | 0.141844 | 470 | 58 | 82 |
| empirical_residual | 0.429766 | 0.107007 | 799 | 1 | 354 |

The uncalibrated model never triggers in this particular budget range because every budget exceeds its point prediction. This is a consequence of the analyst-selected comparison grid, not a general property of uncalibrated policies. CRPS is averaged per flight; Brier is averaged equally over flight-budget pairs, not independent observations. The residual distribution rescaling would algebraically absorb the scalar correction if both were refitted separately; therefore this is a staged comparison, not a factorial attribution of independent effects. No causal inference or superiority claim for other scenarios is warranted. No battery, wind or closed-loop control ablation was performed. No operational policy changes.

Reproduce from repository root:

```bash
python -m scripts.evaluate_empirical_energy_ablation evidence/real_flight/cmu_12683453/flight_metrics.csv results/empirical_energy_ablation.json
```

Numerical evidence was calculated using the equivalent JavaScript algorithm from the committed CSV. Python reproduction and tests await CI. The same test flights have been repeatedly inspected; independent confirmation is still necessary.
