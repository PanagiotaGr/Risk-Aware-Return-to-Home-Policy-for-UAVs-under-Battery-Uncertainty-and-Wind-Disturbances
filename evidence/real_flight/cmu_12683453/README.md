# Empirical energy evidence

Source: [CMU dataset 12683453](https://doi.org/10.1184/R1/12683453). The archive was processed offline; the raw archive is not committed. See [method and limitations](../../../docs/REAL_FLIGHT_VALIDATION.md).

- `report.json`: measured run summary, archive hash, exclusions, split, and errors.
- `flight_metrics.csv`: all 195 segment records, exported from the analysis CSV through a parsed-table transfer (floating-point last-digit differences possible). Recomputed held-out MAE matches the report within 1e-10 Wh.
- `heldout_energy.svg`: scatter plot generated from these 47 test rows.

148 training flights; 47 test flights. Baseline MAE 5.0556 Wh; calibrated MAE 0.5742 Wh. This is offline segment-energy evaluation, not validation of return-to-home outcomes.

![Held-out energy comparison](heldout_energy.svg)
