# Offline empirical RTH decision-rule replay

Source: CMU 12683453 and the committed 195 segment records. This is NOT a flight trajectory replay, a closed-loop simulation, an actual RTH outcome study, or operational validation. The existing `RiskAwareMonteCarloPolicy` can accept an offline subclass of the estimator that supplies normalized empirical energy samples and a hypothetical energy budget. The adapter is confined to the experiment script; it deliberately does not implement spatial, battery or wind prediction. The inherited Wilson interval concerns only Monte Carlo sampling, not physical uncertainty.

148 training segment ratios, 47 previously inspected test segments; 5 hypothetical budget multipliers (0.90, 0.95, 1.00, 1.05, 1.10) per test segment, hence 235 dependent scenarios. The same 8192 draws (seed 1, cross-language deterministic LCG) are reused across all scenarios. The nominal comparison triggers if the normalized budget is below 1.0, equivalent to the deterministic energy rule. The risk-aware comparison triggers if the empirical sampled sufficiency probability is below the existing policy's default tau = 0.95. All design choices are exploratory.

| Decision-rule diagnostic | Deterministic | Risk-aware |
|---|---:|---:|
| Triggers | 94 | 188 |
| Continue despite measured segment exceeding budget | 22 | 0 |
| Trigger despite measured segment fitting budget | 10 | 82 |

More conservative decisions trade fewer observed budget exceedances under continued action for more triggers. A trigger does not imply a successful return, and a sufficient segment budget does not imply a mission should continue. Neither decision label is a real-world accident, emergency or false alarm. Scenarios are not independent; the same test flights and repeated exploratory analyses preclude confirmatory claims. The existing generic spatial EnergyModel differs from the original calibrated multirotor model, so the scalar correction is not transferred to it. No operational control or default policy changes.

Reproduce:

```bash
python scripts/replay_empirical_rth_policy.py evidence/real_flight/cmu_12683453/flight_metrics.csv results/offline_rth_policy_replay.json
```

Numerical evidence computed from the actual committed CSV using the equivalent decision rules and sampling algorithm in JavaScript. Python adapter execution and reproduction test await CI.
