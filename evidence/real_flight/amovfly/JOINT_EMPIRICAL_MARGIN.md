# Joint empirical wind and battery forecast-residual stress replay

Exploratory cross-platform closed-loop energy accounting, **not** a flight-validated probabilistic RTH supervisor. Reuse four 120 s windows from two pinned AMOVFLY hover wind traces, CMU-calibrated power model from directional replay, hypothetical collinear orientations, 8 m/s ground speed, 480 m outbound limit, and 1 Wh reserve. Use 10, 14, 18 Wh initial usable energy scenarios. Reuse the frozen battery indicator slope and causal 30 s smoothed forecasts; obtain 47 residuals from the original three training flights and 52 from the three previously inspected later-date flights. These residuals are prediction errors relative to a logged indicator, not independently measured energy/SoC errors. Multiply by analyst-selected 18 Wh reference and inject each later-flight residual as a constant additive observation bias throughout one simulated mission; the true energy ledger is separate. This does not identify a real measurement error distribution, temporal error model or joint wind/battery law.

Compare 30% observed initial energy threshold, wind-persistence point margin, and the same wind policy with a fixed extra margin. Extra margin is the nonnegative nearest-rank 95th percentile of training residuals multiplied by 18 Wh (0.93667 Wh); this is an empirical scenario choice, **not** a calibrated 95% return probability or confidence bound. Current wind only at decision; no future trace information used. Identical scenarios across policies. No default controller changes.

4 wind windows x 2 orientations x 3 initial budgets x 52 held-out-origin residuals = 1248 paired scenarios, 3744 runs. Repeated windows and residuals are dependent; no binomial intervals or generalization claims.

| Policy | Reserve return | Reserve violation | Depleted | Mean outbound m |
|---|---:|---:|---:|---:|
| Threshold | 312 | 104 | 832 | 454.46 |
| Wind point | 994 | 216 | 38 | 362.19 |
| Wind empirical margin | 1203 | 45 | 0 | 337.00 |

Relative to wind point, +209 reserve returns (16.75 percentage points), -25.19 m mean outbound distance. All results are simulated and dependent on the synthetic error mapping, not evidence of physical safety. JavaScript evaluation on pinned raw logs; Python CI reproduction pending at authoring.

```bash
python -m scripts.evaluate_joint_empirical_margin --download
pytest -q tests/test_joint_empirical_margin.py
```
