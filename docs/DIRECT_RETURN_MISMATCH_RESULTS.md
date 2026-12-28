# Direct-return model mismatch: statistical results

Source: [CI artifact 18042165829](https://github.com/PanagiotaGr/Risk-Aware-Return-to-Home-Policy-for-UAVs-under-Battery-Uncertainty-and-Wind-Disturbances/actions/runs/52274641981/artifacts/18042165829), commit 4795919caacf4552e919f646cf34eea795b010f2.

The experiment contains 720 paired cases per scenario (36 fixed design cells, 20 replicates each). The paired loss difference is (legacy_p-y)^2 - (route_p-y)^2. Positive values favor the route estimator. Percentile intervals use 10,000 bootstrap replicates, resampling paired observations within each fixed regime/distance/SoC cell, with NumPy default_rng seed 20261228 and scenario order as in the report.

| Scenario | Mean difference | Pointwise 95% interval |
|---|---:|---:|
| nominal | 0.178898 | [0.164421, 0.192686] |
| capacity_10 | 0.205786 | [0.195404, 0.215278] |
| capacity_30 | 0.228649 | [0.223884, 0.232120] |
| headwind_1 | 0.214651 | [0.205657, 0.222562] |
| headwind_5 | 0.236179 | [0.234729, 0.237581] |
| energy_10 | 0.203714 | [0.192812, 0.213633] |
| energy_30 | 0.221900 | [0.214930, 0.227607] |
| combined | 0.236928 | [0.235549, 0.238312] |

All pointwise intervals exclude zero. These are exploratory, conditional on the fixed synthetic design, not simultaneous confidence intervals. The scenarios share seeds and must not be treated as independent experiments. The step-energy estimator is structurally closer to the synthetic truth generator; this comparison does not establish real-flight superiority. Under combined mismatch its Brier score increases from 0.042403 to 0.270007. Lower relative loss does not imply adequate absolute calibration or flight safety.

The bootstrap assumes independent replicates within each fixed cell. It does not quantify uncertainty over new environments or model families.
