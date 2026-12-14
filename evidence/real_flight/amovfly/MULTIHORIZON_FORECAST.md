# AMOVFLY multi-horizon causal energy forecasting

Use the nine accepted measured segments in screening_expanded.json (same convenience sample as the 10-second benchmark). For each 5, 10, 20 and 30 s horizon, compare instantaneous power persistence, the previous 10 s mean power, and exponential smoothing with a 5 s half-life. The EWMA update uses the observed inter-sample duration: alpha = 1 - exp(-ln(2) * dt / 5). Initialize at the first selected sample, require at least 10 s history, and evaluate all three methods on the same origin times within each horizon. Origins are at least one horizon apart. The target is integrated V*I using piecewise-linear interpolation at endpoints. No fitted parameters or future power in the predictions.

| Horizon (s) | Windows | Instant MAE (Wh) | Trailing MAE (Wh) | EWMA MAE (Wh) |
|---:|---:|---:|---:|---:|
| 5 | 721 | 0.028794 | 0.024663 | 0.022749 |
| 10 | 362 | 0.059374 | 0.036676 | 0.036292 |
| 20 | 179 | 0.119007 | 0.073407 | 0.066229 |
| 30 | 118 | 0.186174 | 0.083775 | 0.077933 |

EWMA has the lowest pooled MAE at all four horizons, not at every individual flight. Only eight segments contribute to the 30 s horizon. Different horizons have different target windows and counts; do not treat the combined window counts as independent trials. The 10 s history and 5 s half-life are analyst choices evaluated exploratorily, not independently tuned/validated parameters. Segment selection is retrospective. This is smoothing-based persistence, not a trained adaptive aerodynamic model, physical transfer validation of CMU, remaining battery estimation or real RTH safety evaluation.

Reproduce from repository root with the pinned AMOVFLY snapshot:

```bash
python -m scripts.evaluate_amovfly_multihorizon /path/to/AMOVFLY-Dataset evidence/real_flight/amovfly/screening_expanded.json
```

Actual CSV blob identities and energy totals were checked in the equivalent JavaScript analysis. The Python script checks those again when run locally on the source snapshot. Unit tests use analytical synthetic inputs solely for code checking; numerical report is based on actual telemetry. Python reproduction and CI are pending.
