# Relative-airflow variability: retrospective evidence

Source: CMU dataset [DOI 10.1184/R1/12683453](https://doi.org/10.1184/R1/12683453). The original archive SHA-256 is `5079d4719d108277fc6a9c6c1fa5f3bf5f2218767dcee154feb89bf4163de405`. The archive README defines wind_speed as airspeed from the anemometer and wind_angle as the direction of air flowing through the anemometer relative to north. Relative airflow is not an independently measured ambient wind vector.

## Method

Reuse the 195 eligible flight IDs and chronological train/test split from the committed flight_metrics.csv. Reconstruct the same altitude-based segment (first to last sample at least 10 m above initial five-second median; reject gaps above two seconds). Interpolate recorded airspeed onto a five-second grid within each segment and calculate signed consecutive differences as persistence prediction errors. These differences are non-overlapping in elapsed time but not independent (shared endpoints and flights). Percentiles 5 and 95 are fitted to training intervals only with NumPy inverted_cdf; evaluate the original interval on later-date flights, without tuning to test results. Horizon and interval weighting are exploratory analyst choices. Longer flights contribute more intervals.

## Results

| Split | Flights | Intervals | MAE (m/s) | RMSE (m/s) | Coverage |
|---|---:|---:|---:|---:|---:|
| Train | 148 | 3621 | 1.8132 | 2.9476 | 3260/3621 (90.03%) |
| Test | 47 | 1208 | 1.8375 | 3.0272 | 1069/1208 (88.49%) |

Training error interval: [-5.700000, 5.600000] m/s. Date-level metrics are in relative_airflow.json. These results were computed locally from the original CSV inside the user-provided ZIP. The code committed here is the same algorithm with formatting normalized. GitHub CI does not contain the source archive.

## Reproduce

```bash
python scripts/analyze_relative_airflow.py /path/to/12683453.zip evidence/real_flight/cmu_12683453/flight_metrics.csv results/relative_airflow.json
```

This retrospective benchmark uses interpolation of recorded observations, not causal online sensor processing. It does not separate aircraft maneuvers, sensor effects, or atmospheric gusts, and cannot identify ambient-wind uncertainty without validating coordinate conventions, velocity and sensor direction. Do not treat the empirical interval as a certified prediction interval or a flight-control model. No battery-health, SoC, RTH safety or operational claims.
