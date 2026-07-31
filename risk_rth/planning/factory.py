"""Construction of configured return-to-home policies."""

from __future__ import annotations

from risk_rth.planning.policies import (
    DeterministicEnergyPolicy,
    DistanceBasedPolicy,
    FixedBatteryThresholdPolicy,
    RiskAwareMonteCarloPolicy,
    RTHPolicy,
)
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


def build_policy(name: str, config: dict) -> RTHPolicy:
    """Build a policy from a validated name and configuration mapping."""

    if name == "fixed_battery_threshold":
        return FixedBatteryThresholdPolicy(
            threshold_soc=float(config.get("threshold_soc", 0.25))
        )
    if name == "distance_based_rth":
        return DistanceBasedPolicy(max_distance_m=float(config.get("max_distance_m", 350.0)))
    if name == "deterministic_energy_estimate":
        return DeterministicEnergyPolicy()
    if name == "risk_aware_mc":
        estimator = MonteCarloRiskEstimator(n_samples=int(config.get("mc_samples", 512)))
        return RiskAwareMonteCarloPolicy(
            tau=float(config.get("tau", 0.95)), estimator=estimator
        )
    raise ValueError(f"Unknown policy: {name}")
