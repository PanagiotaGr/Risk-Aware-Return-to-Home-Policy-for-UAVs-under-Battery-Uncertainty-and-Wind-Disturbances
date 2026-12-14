# Empirical margin sensitivity

Follow-up to JOINT_EMPIRICAL_MARGIN.md. Reuse exactly its four wind windows, 52 battery residuals, initial budgets, orientations, and power model. Sweep eight analyst-selected multipliers of the training-derived 0.93667265 Wh margin: 0, 0.25, 0.5, 0.75, 1, 1.25, 1.5, 2. Compare 1248 paired scenarios per multiplier (9984 runs, including repeated prior scenarios). Reuse the same trial function, refactor only scenario loading. Results are descriptive, not independent samples or newly held-out data. The sweep was selected after inspecting prior results; do not choose a deployment threshold from it or claim calibrated safety.

| Margin Wh | Reserve returns | Reserve violations | Depleted | Mean outbound m |
|---:|---:|---:|---:|---:|
| 0.000 | 994 | 216 | 38 | 362.19 |
| 0.234 | 1093 | 139 | 16 | 356.15 |
| 0.468 | 1166 | 66 | 16 | 349.87 |
| 0.703 | 1188 | 51 | 9 | 343.26 |
| 0.937 | 1203 | 45 | 0 | 337.00 |
| 1.171 | 1221 | 27 | 0 | 330.61 |
| 1.405 | 1232 | 16 | 0 | 324.52 |
| 1.873 | 1246 | 2 | 0 | 311.73 |

The first tested margin with no depleted trials is 0.937 Wh, but still has 45 reserve violations. At 1.873 Wh, two violations remain and the mean outbound distance falls to 311.73 m. These results depend on the synthetic error-to-energy mapping, cross-platform power model, hypothetical wind orientations, and repeated source data. No actual safety probability or operational parameter recommendation follows. JavaScript computation on pinned raw logs; Python CI reproduction pending at authoring.

```bash
python -m scripts.evaluate_margin_sensitivity --download
pytest -q tests/test_margin_sensitivity.py
```
