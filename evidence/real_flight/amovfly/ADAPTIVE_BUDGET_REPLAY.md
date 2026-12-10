# AMOVFLY adaptive energy-budget decision replay

Use the same nine screened real segments, chronological cutoff and causal 10 s EWMA forecast as previous experiments. Set a common hypothetical budget equal to the point forecast plus a margin in {0, 0.025, 0.05, 0.10, 0.15} Wh. The measured outcome is whether actual 10 s energy is at most that budget. The point model gives probability one for these nonnegative margins; the fixed empirical CDF uses 194 earlier residuals, and the adaptive empirical CDF switches after 20 completed nonoverlapping windows to the last up to 30 residuals within that flight. Reset at each flight. Use the exact empirical CDF rather than Monte Carlo sampling so no numerical sampling error obscures this comparison. Trigger the hypothetical decision if probability < 0.95.

| Model | Brier | Triggers | Continue with shortfall | Trigger with sufficient energy |
|---|---:|---:|---:|---:|
| point | 0.222619 | 0 | 187 | 0 |
| fixed | 0.159419 | 336 | 48 | 197 |
| adaptive | 0.150081 | 501 | 29 | 343 |

The adaptive rule reduces observed shortfall while continuing but triggers more frequently. At margin 0.15 Wh, shortfalls are identical for the fixed and adaptive rules (six), despite more adaptive triggers. The point comparator never triggers by design of the nonnegative margin grid; this is not evidence that a conventional deterministic RTH policy never triggers. The 840 scenarios reuse 168 windows from five flights and are dependent. Margins, tau, and adaptation history are exploratory choices; the same data have been inspected before. No actual battery remaining energy, return trajectory, or real RTH outcomes are measured here. No controller changes, safety certification or calibrated operational probabilities.

Reproduce with the pinned AMOVFLY snapshot:

```bash
python -m scripts.evaluate_amovfly_adaptive_budget /path/to/AMOVFLY-Dataset evidence/real_flight/amovfly/screening_expanded.json
```

Numerical report computed from actual source CSVs with verified blob IDs and integrated energy, using an equivalent JavaScript routine. Python reproduction and analytical tests await CI. No raw data redistributed.
