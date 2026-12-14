# Online EWMA residual interval monitoring

Use the identical nine accepted AMOVFLY segments and chronological split from the prior study. The fixed interval is learned on 194 earlier windows. For each later flight, start from those bounds; after 20 completed nonoverlapping 10-second target windows, replace the fixed bounds by nearest-rank 5th/95th percentiles of up to the last 30 completed residuals from that flight alone. Score the next target before revealing its residual. The history resets at each flight. This is a causal prequential replay conditional on retrospectively selected segments, not a held-out evaluation of a fixed model.

| Method | Covered | Above | Below | Mean width (Wh) |
|---|---:|---:|---:|---:|
| Fixed | 93/168 | 39 | 36 | 0.098564 |
| Adaptive | 123/168 | 21 | 24 | 0.152110 |

Coverage increases from 55.36% to 73.21%, but remains below 90%. The interval becomes wider and only 86 windows use updated bounds. Cold start requires about 200 seconds of completed targets; short flights may never adapt. The 20/30-window choices are exploratory and were not tuned or verified on a new dataset. Window dependence, platform/date confounding, and the small convenience sample preclude population or safety guarantees. No real RTH outcomes or remaining-capacity measurements are evaluated. This is not a conformal guarantee or an operational controller.

Reproduce with the pinned AMOVFLY source:

```bash
python -m scripts.evaluate_amovfly_online_residuals /path/to/AMOVFLY-Dataset evidence/real_flight/amovfly/screening_expanded.json
```

Numerical results computed from nine actual CSVs, matching blob IDs and integrated energy, using equivalent JavaScript calculations. Python tests check target leakage and cold start; Python reproduction awaits CI. No raw telemetry is redistributed.
