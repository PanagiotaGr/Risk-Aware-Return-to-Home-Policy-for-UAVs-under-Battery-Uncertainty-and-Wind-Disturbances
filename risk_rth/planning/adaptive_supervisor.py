"""Experimental adaptive decision adapter for the mission supervisor."""

from dataclasses import dataclass

import numpy as np

from risk_rth.estimation.adaptive_risk import AdaptiveRiskEstimator
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor, SupervisorDecision


@dataclass
class AdaptiveMissionSupervisor:
    """Reuse the existing action policy with corrected model point estimates.

    The caller owns telemetry synchronization, observer updates and vehicle
    execution. This adapter does not provide a certified chance constraint.
    """

    adaptive: AdaptiveRiskEstimator
    supervisor: RiskAwareMissionSupervisor

    def __post_init__(self) -> None:
        if self.supervisor.selector.estimator != self.adaptive.estimator:
            raise ValueError("Supervisor and adaptive estimator must use the same risk model")

    def decide(
        self,
        position: np.ndarray,
        destinations: dict[str, np.ndarray],
        observed_soc: float,
        rng: np.random.Generator,
        mission_progress: float,
        time_s: float = 0.0,
    ) -> SupervisorDecision:
        battery = self.adaptive.battery
        soc = battery.soc if battery.ready else observed_soc
        return self.supervisor.decide(
            position=position,
            destinations=destinations,
            estimated_soc=soc,
            battery=battery.battery,
            wind=self.adaptive.wind.wind,
            energy=self.adaptive.energy.energy,
            rng=rng,
            mission_progress=mission_progress,
            time_s=time_s,
        )
