# Closed-Loop Risk-Aware Return-to-Safety

The repository now contains two related closed-loop recovery paths.

## Multi-destination recovery

`MissionSimulator2D.run_risk_aware_recovery` repeatedly evaluates home and configured alternate landing sites. All destinations are assessed using common Monte Carlo draws for battery and wind uncertainty. The home safe-arrival lower confidence bound controls the recovery trigger. Once recovery is required, a destination selector chooses the recovery site.

Two selectors are available for the paper benchmark:

- **RiskAwareDestinationSelector** — ranks destinations conservatively by safe-arrival lower confidence bound, then point probability, then expected energy.
- **NearestAlternateDestinationSelector** — a geometric contingency baseline that selects the nearest alternate once the same home-feasibility trigger fires.

This separation tests whether any benefit comes from merely having an alternate landing site or from **risk-aware destination selection**.

## Sequential mission supervisor

`MissionSimulator2D.run_supervised` executes decisions from `RiskAwareMissionSupervisor`. The current 2D simulator can physically execute:

- `CONTINUE_MISSION`;
- `REDUCE_SPEED`;
- `HOLD_POSITION`;
- `RETURN_HOME_DIRECT`;
- `LAND_AT_ALTERNATE_SITE`;
- `EMERGENCY_LAND`.

Recovery destinations are committed once selected. Hold and reduced-speed actions can be reconsidered at later decision epochs.

Actions that require models not present in the current 2D simulator—such as altitude-dependent wind exploitation or full wind-aware route optimization—remain research targets and must not be reported as experimentally evaluated actions.

## Truth-versus-belief separation

The simulator now distinguishes:

- **truth models**, which generate simulated battery drain and wind-dependent execution;
- **belief models**, which the policy uses for risk estimation and decisions.

The three belief models (battery, wind, energy) can be overridden independently. This supports explicit tests of optimistic capacity estimates, battery-health mismatch, wind forecast bias, underestimated wind variance, and energy-model error.

## Evidence boundary

The current environment is simulation-only. The recovery probabilities are conditional on the assumed belief models and finite Monte Carlo samples. They are not formal guarantees, certified chance constraints, or evidence of real-aircraft safety.
