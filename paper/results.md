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
