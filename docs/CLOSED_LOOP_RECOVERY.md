# Closed-loop risk-aware recovery

`MissionSimulator2D.run_risk_aware_recovery` integrates conservative recovery-destination selection into the controlled 2D simulator.

At configurable decision epochs, the simulator assesses home and any configured alternate landing sites with the same Monte Carlo random draws through `RiskAwareDestinationSelector`. The nominal mission continues while the lower confidence bound for home is at least the configured minimum safe probability. If that bound falls below the threshold, the simulator commits to the selector's least-risk recovery destination.

The trajectory history records the point safe-arrival estimate, its lower confidence bound, whether recovery has been triggered, and whether the selected destination is home or an alternate landing site.

This remains a simulation-only research feature. The current 2D simulator executes direct motion to a selected recovery destination. Hold, speed changes, altitude changes, wind-aware rerouting, and other actions represented by `SequentialRiskPolicy` require corresponding dynamics and path models before they can be evaluated as physically meaningful closed-loop actions.
