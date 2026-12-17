# Wind model mismatch and temporal correlation

The previous step-energy validation used a synthetic truth family consistent
with the forecast. This independent stress grid deliberately separates the
forecast wind belief from realized synthetic wind. Both policy arms receive
the same nominal belief and consume identical frozen truth prefixes within
each scenario and seed. The forecast never receives future wind draws.

The optional wind_truth mapping overrides only the truth generator. An AR(1)
residual uses rho = exp(-dt / correlation_time) and innovation standard
deviation sigma * sqrt(1 - rho^2), initialized from its stationary Gaussian.
The existing independent generator and seed stream are unchanged.

Four predefined round-trip scenarios use 20 seeds each, two policies and
fixed 450 m target geometry (160 outcomes). They isolate matched control,
temporal correlation, mean bias, and combined bias/variance/gust/correlation.
Seeds are distinct across strata; this is paired across policies, not across
weather regimes. No parameters are tuned to the results.

Reports retain the raw trials, frozen wind artifacts, exact configuration
snapshots and hashes, and per-scenario paired endpoint statistics. Compare
energy depletion, target attainment, home arrival, full mission and arrival
with reserve. Pooling is descriptive only. Both estimators still assume the
nominal wind belief; this is a robustness test, not a new adaptive estimator.
No real atmospheric validation or physical flight safety is claimed.
