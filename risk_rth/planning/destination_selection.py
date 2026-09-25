"""Risk-aware selection among home and alternate landing destinations."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator, RiskEstimate


@dataclass(frozen=True)
class DestinationAssessment:
    """Safe-arrival assessment for a candidate recovery destination."""

    name: str
    position_xy_m: NDArray[np.float64]
    estimate: RiskEstimate

    @property
    def mean_required_energy_wh(self) -> float:
        return float(np.mean(self.estimate.required_energy_samples_wh))


class RiskAwareDestinationSelector:
    """Compare home and alternate sites using common-random-number estimates.

    Selection is conservative: among candidates whose lower confidence bound
    exceeds ``minimum_safe_probability``, choose the one with the highest lower
    bound, then highest point estimate, then lowest expected energy. If no
    destination passes the threshold, return the least-risk candidate while
    leaving emergency handling to the mission supervisor.
    """

    def __init__(
        self,
        minimum_safe_probability: float = 0.95,
        estimator: MonteCarloRiskEstimator | None = None,
    ) -> None:
        if not 0.0 <= minimum_safe_probability <= 1.0:
            raise ValueError("minimum_safe_probability must lie in [0, 1]")
        self.minimum_safe_probability = minimum_safe_probability
        self.estimator = estimator or MonteCarloRiskEstimator()

    def assess(
        self,
        position: NDArray[np.float64],
        destinations: dict[str, NDArray[np.float64]],
        estimated_soc: float,
        battery: BatteryModel,
        wind: WindModel,
        energy: EnergyModel,
        rng: np.random.Generator,
        time_s: float = 0.0,
    ) -> list[DestinationAssessment]:
        estimates = self.estimator.estimate_destinations(
            position=position,
            destinations=destinations,
            estimated_soc=estimated_soc,
            battery=battery,
            wind=wind,
            energy=energy,
            rng=rng,
            time_s=time_s,
        )
        return [
            DestinationAssessment(
                name=name,
                position_xy_m=destinations[name],
                estimate=estimate,
            )
            for name, estimate in estimates.items()
        ]

    def select(
        self,
        assessments: list[DestinationAssessment],
        position: NDArray[np.float64] | None = None,
    ) -> DestinationAssessment:
        if not assessments:
            raise ValueError("at least one destination assessment is required")
        feasible = [
            item for item in assessments if item.estimate.ci_low >= self.minimum_safe_probability
        ]
        pool = feasible or assessments
        return max(
            pool,
            key=lambda item: (
                item.estimate.ci_low,
                item.estimate.p_safe,
                -item.mean_required_energy_wh,
            ),
        )


class NearestAlternateDestinationSelector(RiskAwareDestinationSelector):
    """Contingency baseline that diverts to the geometrically nearest alternate.

    The trigger condition remains the same probabilistic home-feasibility check
    used by the closed-loop recovery simulator. Once that trigger fires, this
    baseline ignores destination-specific risk ranking and chooses the nearest
    configured alternate site. It isolates the value of risk-aware destination
    selection from the value of merely having an alternate site available.
    """

    def select(
        self,
        assessments: list[DestinationAssessment],
        position: NDArray[np.float64] | None = None,
    ) -> DestinationAssessment:
        if not assessments:
            raise ValueError("at least one destination assessment is required")
        alternates = [item for item in assessments if item.name != "home"]
        if not alternates:
            return super().select(assessments, position=position)
        if position is None:
            raise ValueError("position is required for nearest-alternate selection")
        return min(
            alternates,
            key=lambda item: float(np.linalg.norm(item.position_xy_m - position)),
        )
