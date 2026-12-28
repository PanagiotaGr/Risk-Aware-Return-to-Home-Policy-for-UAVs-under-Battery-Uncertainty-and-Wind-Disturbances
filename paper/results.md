# Results and discussion

## Controlled direct-return mismatch evaluation

The fixed design combines three wind regimes, three return distances, four estimated SoC levels, and twenty replicates per cell. Eight stress scenarios share case seeds. The event is required energy to the specified destination not exceeding usable energy above reserve. Forecast models are held fixed; only synthetic truth parameters change.

| Scenario | Legacy Brier | Step-energy Brier | Event frequency (%) |
|---|---:|---:|---:|
| Nominal | 0.2213 | 0.0424 | 33.06 |
| Capacity -10% | 0.2519 | 0.0461 | 29.17 |
| Capacity -30% | 0.3313 | 0.1027 | 20.83 |
| Headwind +1 m/s | 0.2752 | 0.0606 | 26.53 |
| Headwind +5 m/s | 0.4295 | 0.1933 | 10.42 |
| Energy +10% | 0.2493 | 0.0456 | 29.44 |
| Energy +30% | 0.2930 | 0.0711 | 24.72 |
| Combined | 0.5069 | 0.2700 | 2.64 |

The route-integrated estimator exhibits lower Brier loss across this fixed design. Its loss nevertheless increases substantially under combined mismatch. The event frequency is a property of the synthetic truth cases, not a policy-specific flight success rate.

## Limitations

The truth generator shares the step-energy functional form, favoring structural agreement with that estimator. Scenarios are paired rather than independent, and pointwise bootstrap intervals are not simultaneous intervals. The experiment is not a closed-loop flight test, does not assess collision risk, and cannot establish hardware safety. Independent platform-identified truth models and prospective flight validation remain necessary.

## Reproducibility

See [statistical analysis](../docs/DIRECT_RETURN_MISMATCH_RESULTS.md), [experiment source](../scripts/evaluate_model_mismatch.py), and [CI run](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/52274641981).

## Joint adaptive risk estimation — synthetic telemetry

A paired synthetic experiment compares five estimators across 1,000 scenarios per telemetry condition, using 1,024 Monte Carlo samples per forecast. The same reserve-sufficiency events are used in both conditions (event frequency 0.631).

| Estimator | Ideal Brier | Noisy Brier |
|---|---:|---:|
| Baseline | 0.28232 | 0.27682 |
| Battery | 0.24136 | 0.23325 |
| Energy | 0.24243 | 0.23817 |
| Wind | 0.16895 | 0.17092 |
| Joint | 0.02264 | 0.07578 |

Joint adaptation reduces Brier loss by 92.0% and 72.6%, respectively, relative to the baseline. This is a synthetic fixed-route energy-reserve forecast experiment, not evidence of closed-loop flight safety. The telemetry noise parameters are assumed rather than hardware-calibrated. Observer point estimates do not represent a calibrated joint posterior.

Reproduce: `python -m scripts.evaluate_adaptive_statistics`.
Evidence: [successful CI run](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/52278267732), [statistics artifact](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/52278267732/artifacts/18043550474).
