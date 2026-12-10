# Real flight energy validation (offline)

Status: integration prototype; **not yet executed on the published data**.
The original simulation and its safety supervisor are unchanged.

## Dataset

Rodrigues et al., *In-flight positional and energy use data set of a DJI
Matrice 100 quadcopter for small package delivery*, Scientific Data 8, 155
(2021). Paper DOI: https://doi.org/10.1038/s41597-021-00930-x
Data DOI: https://doi.org/10.1184/R1/12683453
Download `flights.zip` from the official dataset page:
https://kilthub.cmu.edu/articles/dataset/Data_Collected_with_Package_Delivery_Quadcopter_Drone/12683453

Keep raw data outside version control. Preserve the archive and its SHA-256.
The script expects the documented per-flight CSV schema (flight, route, time,
wind_speed, battery_voltage, battery_current, payload). Verify these fields
and route labels on the downloaded release before interpreting any results.

## Run

Install the existing package with `python -m pip install -e '.[dev]'`.
Set MASS_KG and ROTOR_AREA_M2 to independently verified **unloaded aircraft
mass including flight battery and sensors**, and total rotor disk area
in square metres, respectively. Do not select these values using the test data.

```bash
python scripts/validate_real_flight_energy.py \
  --archive data/raw/flights.zip \
  --mass-kg "$MASS_KG" \
  --rotor-area-m2 "$ROTOR_AREA_M2" \
  --seed 42 \
  --output results/real_flight/energy_validation.json
```

Measured electrical energy is trapezoidal integration of voltage times current
over the recorded time in seconds, divided by 3600. The comparison uses the
existing generic multirotor power model with the recorded anemometer airspeed
and payload. It is an offline, contemporaneous-sensor comparison, **not** a
forecast of unobserved future wind. Vertical power is omitted, so takeoff and
landing mismatch may contribute to error. No conversion to ambient wind vector
is assumed. Route codes R1–R7 are selected; other records are excluded and
logged, as are malformed data, gaps above the configurable threshold and
unsupported current signs. The threshold is an analyst choice, not validated
sensor metadata.

The script fits one multiplicative energy correction on 80% of eligible
flight IDs and reports baseline/calibrated MAE, RMSE and bias on the other
20%. No sample-level random split; duplicate flight IDs fail the evaluation.
A random flight split does not ensure independence across dates, battery packs,
or conditions. Before publication, add date/condition-grouped validation,
sensitivity to gap thresholds, and external-platform validation. The scale is
not installed into the simulation or controller automatically.

The published logs do not establish true SoC, usable capacity, battery health
or labels for counterfactual RTH failures. Do not report real safe-arrival
probabilities, RTH success rates, or operational readiness from these results.
A further stage requires suitable battery ground truth and independent
closed-loop evaluation, with any replay or counterfactual explicitly labeled.

Reports retain the archive hash, seed, model inputs, exclusions, flight split
and per-flight energy. Record the Git revision, Python/package versions and
exact command alongside each report. No numeric results are supplied until
the official archive is processed.
