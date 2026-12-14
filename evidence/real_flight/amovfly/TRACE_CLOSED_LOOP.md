# Trace-driven closed-loop RTH simulation pilot

The existing MissionSimulator2D is used with a research-only duck-typed energy adapter. In each simulated 10 s step, consume the next integrated measured electrical-energy block from a pinned AMOVFLY segment, regardless of simulated direction, velocity or wind. This is a counterfactual trace replay, not an aerodynamic model. Position and simulated remaining energy evolve under the policy, which commits to return when triggered. The original controller and defaults are unchanged.

Use contiguous 10 s blocks with exact endpoint integration. The first block is an external observed warm-up, excluded from simulated capacity drain. The EWMA of completed block energies uses alpha=0.75 (5 s half-life on the 10 s grid); this is a block-energy predictor, distinct from the earlier sample-level EWMA. Fit the 95th nearest-rank residual quantile on 197 residuals from the four earlier calibration flights. The resulting margin is 0.035232280 Wh. In later flights, compare point (zero margin), fixed, and adaptive (maximum of fixed and local 95th residual quantile after five completed mission blocks, last ten retained). Forecast one next outward step plus return from the next grid point by multiplying the nonnegative predicted block energy plus margin by the required number of blocks. This assumes a constant forecast across the remaining trip; the per-block quantile is NOT a calibrated joint return probability. No Monte Carlo, battery uncertainty or physical wind transfer in this pilot.

Four later traces have at least 21 full blocks, enough for warm-up and a 200 s out-and-back trip. One short later trace is excluded. Synthetic mission assumptions: 800 m outbound target, 8 m/s, 10 s decision/step, zero battery reserve, exact simulated SoC, budgets 8/12/16 Wh. Every policy sees the same trace prefix and budget until termination; no future trace samples enter its decision. There are 12 paired scenarios and 36 simulated runs, not 36 real flights.

| Model | Completed | Depleted | Reached target | Mean outbound m |
|---|---:|---:|---:|---:|
| point | 11/12 | 1 | 6 | 660.00 |
| fixed | 12/12 | 0 | 4 | 646.67 |
| adaptive | 12/12 | 0 | 4 | 640.00 |

Both margin rules avoid the single depletion observed under the point rule in this fixture; the adaptive variant does not improve the completion count over fixed and travels slightly less on average. No safety guarantee or significance claim. All scenario settings, margins and history choices are exploratory; traces have already been inspected. Measured power comes from other trajectories and cannot represent a real counterfactual return under changed wind or direction. SoC and capacities are simulated, not measured battery states. The legacy simulator's immediate-home-trigger behavior is explicitly excluded by a budget check. No operation on real aircraft.

Reproduce:

```bash
python -m scripts.evaluate_amovfly_trace_closed_loop /path/to/AMOVFLY-Dataset evidence/real_flight/amovfly/screening_expanded.json
```

Numerical evidence was computed from actual telemetry with an equivalent JavaScript loop mirroring MissionSimulator2D. The new Python adapter and analytical tests await CI; the real-data replay is not run by CI. No raw telemetry redistributed.
