# AMOVFLY causal energy forecast pilot

Source: [AMOVFLY](https://github.com/YujiaoHu/AMOVFLY-Dataset), DOI [10.1109/TITS.2026.3728060](https://doi.org/10.1109/TITS.2026.3728060). Use the nine accepted segments from the 12-file screening manifest in PR #67. The source is independent of the CMU dataset, but this experiment does not transfer the CMU-fitted model. Platform masses and rotor geometry could not be verified from accessible documentation, so no assumed physical parameters are substituted.

At each observation t, predict the next 10 s of electrical energy either using the current measured power times 10 s, or using the energy integrated over the previous 10 s. Predictions use only measurements at or before t. For scoring, use trapezoidal integration of V*I with piecewise-linear interpolation at the exact horizon endpoint. Start at the first eligible sample after 10 s of history; select subsequent origins at least 10 s apart. The target windows do not overlap, although predictions/errors and adjacent flights may be dependent. Segment selection is retrospective. No fitting or tuning of either predictor.

| Predictor | Windows | MAE Wh | RMSE Wh | Bias Wh |
|---|---:|---:|---:|---:|
| Instantaneous power | 362 | 0.059374 | 0.088585 | -0.001999 |
| Previous 10 s average power | 362 | 0.036676 | 0.051751 | 0.000959 |

Trailing history reduces MAE in all nine selected segments. This is a convenience sample and analyst-selected horizon; no statistical significance or safety claim. It is not a forecast of future wind or battery capacity. The future target is measured energy, not an actual return outcome. The prior 10 s integration uses only past samples, including interpolation of its left endpoint. No controller changes.

Reproduce after merging PR #67:

```bash
python -m scripts.evaluate_amovfly_causal_forecast /path/to/AMOVFLY-Dataset evidence/real_flight/amovfly/screening_expanded.json
```

The numerical report was computed by the equivalent JavaScript routine from all nine actual source CSVs with verified blob identifiers and matching integrated segment energy. Python reproduction and synthetic analytical unit tests await CI. The script additionally verifies Git blob hashes locally. No raw telemetry is redistributed.
