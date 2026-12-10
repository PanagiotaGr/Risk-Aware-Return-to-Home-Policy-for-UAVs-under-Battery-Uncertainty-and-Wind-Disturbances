# Chronological EWMA uncertainty benchmark

Source: [AMOVFLY](https://github.com/YujiaoHu/AMOVFLY-Dataset), pinned source and metadata blob in the JSON report. Reuse the nine accepted screening segments and 10 s forecasts with 10 s warm-up and 5 s EWMA half-life. Split by date before 2024-11-22 versus on/after that date (four calibration flights, five test flights). The cutoff divides the observed dates into four earlier and four later dates, not a prospectively registered split. Fit nearest-rank 5th and 95th percentiles of actual-minus-predicted energy on the 194 earlier windows only. No test residuals enter the quantiles.

The resulting additive bounds are -0.0545003010 and +0.0440641302 Wh. Of 168 later windows, 93 are covered (55.36%), 39 exceed the upper bound and 36 fall below the lower bound. Nominal central coverage is 90%.

| Test flight | Windows | Covered | Above | Below |
|---|---:|---:|---:|---:|
| UavY_P200A20S8_1.csv | 2 | 2 | 0 | 0 |
| UavR_P400A40VarS8_1.csv | 51 | 37 | 7 | 7 |
| UavR_P200VarAS8_7.csv | 45 | 19 | 13 | 13 |
| UavY_P0VarAS8_1.csv | 38 | 21 | 9 | 8 |
| UavY_P0VarAS8_7.csv | 32 | 14 | 10 | 8 |

Calibration comprises G and Y platforms; evaluation comprises R and Y. Platform and temporal distribution changes are confounded. The convenience sample is small, windows are dependent, and this experiment does not establish a causal explanation for the undercoverage. Earlier exploratory analyses inspected the same nine flights. No claim of independent confirmation, conformal coverage, remaining capacity or actual RTH safety. Do not deploy the interval as a validated safe-return threshold. The empirical failure motivates additional data and prospective platform-stratified evaluation, rather than tuning on the test data.

Reproduce with the pinned AMOVFLY snapshot:

```bash
python -m scripts.evaluate_amovfly_chronological_uncertainty /path/to/AMOVFLY-Dataset evidence/real_flight/amovfly/screening_expanded.json
```

Numerical results were computed directly from the nine real CSVs and matched metadata with the equivalent JavaScript algorithm; the new Python implementation and synthetic unit test await CI. This PR builds on #69 and must be merged after it.
