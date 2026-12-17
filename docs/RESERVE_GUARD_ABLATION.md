# Reserve guard ablation

Dependent on PR #134. Compare identical step-energy estimators and policy
weights, with and without the continuation reserve guard. Both arms share
fixed battery truth, forecast assumptions and a frozen wind file per seed.
Five existing scenarios, 20 seeds each, 200 simulated outcomes. No adaptive
observer is used in this comparison, so the guard is the isolated change.

The guard uses a predetermined 1 Wh heuristic buffer, not a calibrated
one-step bound. The existing scenario minimum additional reserve (5 Wh by
default) remains unchanged. This experiment reuses prior seeds to support a
diagnostic ablation; it is not an independent held-out confirmation. The
forced return after target arrival remains in round-trip mode. Outcomes
are geometric arrivals or simulated failures, not physical landings.

The paired report includes per-scenario endpoints, energy depletion,
early return and reserve retention, with verified wind hashes and exact
configuration snapshots. No new flight control changes are introduced.
