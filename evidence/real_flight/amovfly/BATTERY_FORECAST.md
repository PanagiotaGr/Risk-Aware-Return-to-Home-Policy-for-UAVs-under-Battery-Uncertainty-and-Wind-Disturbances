# Causal 30-second battery indicator forecast

An exploratory follow-up on the same three later-date flights already examined in the battery indicator pilot, not fresh independent validation. The source and raw SHA pins are inherited from battery_indicator.json; use its training-only slope unchanged (0.257786355 fraction/Ah). Predict the *reported* future battery indicator, not true SoC. Current and indicator are observed through the issue time only. Compare persistence, current-based decline over 30 s at constant observed current, and the same decline using causal exponentially smoothed current and indicator (5 s half-life). Start after 10 s warmup, issue forecasts at least 30 s apart, interpolate target only for evaluation. Clip predictions to [0,1]. Segment boundaries are retrospective and not a causal flight-phase detector. No battery-specific tuning. The horizon, smoothing and warmup are analyst choices after the earlier pilot, not a preregistered protocol.

| Model | Pooled MAE (percentage points) | Bias (percentage points) |
|---|---:|---:|
| Persistence | 3.123 | +3.044 |
| Current | 2.078 | -0.978 |
| Smoothed | 2.060 | -0.183 |

52 windows, three previously inspected flights. The smoothed model improves pooled MAE by 34.05% relative to persistence, but only 0.019 percentage points relative to current, and is worse on one flight. Windows share flights; no independent-sample inference or safety claim. This is indicator prediction rather than ground-truth SOC or SOH estimation. Numerical pilot computed on pinned raw logs via equivalent JavaScript; Python CI reproduction pending at authoring. No policy/default model changes.

```bash
python -m scripts.evaluate_amovfly_battery_forecast --download
pytest -q tests/test_amovfly_battery_forecast.py
```
