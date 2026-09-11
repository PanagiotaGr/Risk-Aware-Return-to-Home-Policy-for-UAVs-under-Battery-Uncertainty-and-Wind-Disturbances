"""Closed-loop decision layer for executable multi-action mission management."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.action_candidates import build_recovery_candidates
from risk_rth.planning.destination_selection import (
    DestinationAssessment,
    RiskAwareDestinationSelector,
)
from risk_rth.planning.sequential_policy import (
    ActionEvaluation,
    MissionAction,
    SequentialRiskPolicy,
)


@dataclass(frozen=True)
class SupervisorDecision:
    evaluation: ActionEvaluation
    destination_name: str | None = None
    destination_xy_m: np.ndarray | None = None


class RiskAwareMissionSupervisor:
    """Evaluate shared uncertainty once and choose an executable action.

    This class deliberately separates probabilistic decision logic from vehicle
    dynamics. It does not claim that unmodelled actions such as altitude changes
    or wind-optimal rerouting are executable in the current 2D simulator.
    """

    def __init__(
        self,
        selector: RiskAwareDestinationSelector,
        policy: SequentialRiskPolicy,
    ) -> None:
        self.selector = selector
        self.policy = policy

    def decide(
        self,
        position: np.ndarray,
        destinations: dict[str, np.ndarray],
        estimated_soc: float,
        battery: BatteryModel,
        wind: WindModel,
        energy: EnergyModel,
        rng: np.random.Generator,
        mission_progress: float,
        time_s: float = 0.0,
    ) -> SupervisorDecision:
        assessments = self.selector.assess(
            position=position,
            destinations=destinations,
            estimated_soc=estimated_soc,
            battery=battery,
            wind=wind,
            energy=energy,
            rng=rng,
            time_s=time_s,
        )
        candidates = build_recovery_candidates(
            assessments=assessments,
            battery=battery,
            estimated_soc=estimated_soc,
            mission_progress=mission_progress,
            safe_return_threshold=self.policy.safe_return_threshold,
        )
        selected = self.policy.select(candidates)
        destination = self._destination_for(selected, assessments)
        return SupervisorDecision(
            evaluation=selected,
            destination_name=destination.name if destination is not None else None,
            destination_xy_m=(
                destination.position_xy_m.copy() if destination is not None else None
            ),
        )

    @staticmethod
    def _destination_for(
        selected: ActionEvaluation,
        assessments: list[DestinationAssessment],
    ) -> DestinationAssessment | None:
        if selected.action == MissionAction.RETURN_HOME_DIRECT:
            return next(item for item in assessments if item.name == "home")
        if selected.action == MissionAction.LAND_AT_ALTERNATE_SITE:
            alternates = [item for item in assessments if item.name != "home"]
            if not alternates:
                return None
            feasible = [item for item in alternates if item.estimate.ci_low > 0.0]
            pool = feasible or alternates
            return max(
                pool,
                key=lambda item: (
                    item.estimate.ci_low,
                    item.estimate.p_safe,
                    -item.mean_required_energy_wh,
                ),
            )
        return None
