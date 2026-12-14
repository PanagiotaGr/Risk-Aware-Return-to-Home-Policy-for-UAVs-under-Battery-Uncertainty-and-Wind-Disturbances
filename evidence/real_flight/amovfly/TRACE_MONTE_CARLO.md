# Paired conditional Monte Carlo: closed-loop trace replay

This extends the trace-driven pilot without changing production policies or simulator defaults. The original four chronologically held-out long AMOVFLY traces are reused; they are already inspected and are not an independent confirmatory dataset.

## Design

- Pinned source and blob-checked screening manifest, unchanged chronological cutoff (2024-11-22), four earlier calibration traces, 197 calibration residuals. Fixed margin 0.03523227990163402 Wh from the 95th nearest-rank residual quantile.
- Four later traces have 32, 26, 19 and 13 eligible contiguous 21-block windows. One shorter later trace remains excluded. Each window contains one externally observed 10 s warm-up block and 20 potential mission blocks.
- 1,000 draws per trace, with replacement. Equal weight across traces. For each draw sample a discrete uniform eligible window start and uniform synthetic available capacity in [8,16) Wh, independent of start. Portable xorshift32 PRNG, seed 20261210; sorted paths, start draw then capacity draw.
- Compare point, fixed and adaptive on the same window and capacity using the pilot adapter, 800 m target, 8 m/s, 10 s decision interval, exact simulated SoC, zero reserve. All decisions use only completed blocks. No direction-dependent wind coupling or battery estimation uncertainty. Initial budget admissibility check from the pilot remains in force.
- 4,000 paired scenarios, 12,000 policy runs. Full mission means both reaching the outbound target and completing the return; this differs from the pilot's outbound-target-only count.

## Results

| Policy | Completed | Depleted | Full mission | Mean outbound (m) |
|---|---:|---:|---:|---:|
| Point | 3652/4000 | 348 | 1571 | 689.14 |
| Fixed | 3855/4000 | 145 | 1450 | 675.76 |
| Adaptive | 3932/4000 | 68 | 1036 | 647.12 |

Adaptive versus fixed: 77 adaptive-only completions, zero fixed-only completions, +1.925 percentage points in completion and -28.64 m mean outbound distance. Conditional Monte Carlo standard errors are 0.2161 percentage points and 0.6319 m respectively. These quantify finite simulation sampling error only: for paired differences, use the square root of the sum of within-trace sample variances divided by each stratum size, divided by the number of strata. They do not measure between-flight uncertainty or provide an inference about real flight safety.

The adaptive margin reduces depletion in this synthetic experiment but also reduces completed full-target missions. No superiority at matched mission utility, no calibrated probability guarantee, and no claim of real aircraft performance. All sampled capacities and window distributions are exploratory choices. Overlapping windows and repeated traces do not create independent real flights. The earlier real-data analysis is not an independent test of these choices.

## Reproduction and validation status

```bash
python -m scripts.evaluate_amovfly_trace_monte_carlo /path/to/AMOVFLY-Dataset evidence/real_flight/amovfly/screening_expanded.json --draws 1000 --seed 20261210
```

The checked-in numbers were computed from pinned source CSVs using a separate JavaScript grid replay, checking each source blob identity, segment length, integrated energy, metadata identity and reproducing all 36 pilot rows (including remaining SoC within 1e-10). The Python implementation invokes MissionSimulator2D through the pilot adapter. The new synthetic unit tests check reproducibility, paired inputs, summary and PRNG. Full Python telemetry reproduction has not yet been executed; CI synthetic tests are not a substitute. No raw telemetry redistributed. Simulation only.
