"""Sequential multi-action mission-management policy."""

from __future__ import annotations
import math
from dataclasses import dataclass
from enum import Enum


class MissionAction(str, Enum):
    CONTINUE_MISSION = "CONTINUE_MISSION"
    RETURN_HOME_DIRECT = "RETURN_HOME_DIRECT"
    RETURN_HOME_ENERGY_OPTIMAL = "RETURN_HOME_ENERGY_OPTIMAL"
    REROUTE_AROUND_HEADWIND = "REROUTE_AROUND_HEADWIND"
    HOLD_POSITION = "HOLD_POSITION"
    REDUCE_SPEED = "REDUCE_SPEED"
    CLIMB_FOR_WIND_ADVANTAGE = "CLIMB_FOR_WIND_ADVANTAGE"
    DESCEND_FOR_WIND_AVOIDANCE = "DESCEND_FOR_WIND_AVOIDANCE"
    LAND_AT_ALTERNATE_SITE = "LAND_AT_ALTERNATE_SITE"
    EMERGENCY_LAND = "EMERGENCY_LAND"
    ABORT_MISSION = "ABORT_MISSION"


@dataclass(frozen=True)
class ActionEvaluation:
    action: MissionAction
    mission_progress: float
    expected_energy_wh: float
    probability_safe_completion: float
    probability_safe_return: float
    residual_energy_mean_wh: float
    residual_energy_variance_wh2: float
    wind_exposure: float
    time_cost_s: float
    safety_feasible: bool
    recovery_value: float = 0.0
    score: float = float("-inf")
    destination_name: str | None = None


@dataclass(frozen=True)
class PolicyWeights:
    energy: float = 0.02
    risk: float = 10.0
    uncertainty: float = 0.2
    reserve: float = 0.05
    recoverability: float = 1.0


@dataclass
class ReturnDecisionGuard:
    """Two-threshold hysteresis guard for stable return decisions.

    ``enter_return_threshold`` is the probability below which return mode is
    entered. ``exit_return_threshold`` must be larger, preventing chatter when
    the estimated probability fluctuates around a single threshold. When
    ``irreversible`` is true, a return decision cannot be cancelled in flight.
    """

    enter_return_threshold: float = 0.95
    exit_return_threshold: float = 0.98
    minimum_dwell_steps: int = 2
    irreversible: bool = True
    returning: bool = False
    _steps_in_state: int = 0

    def __post_init__(self) -> None:
        if not 0.0 <= self.enter_return_threshold <= 1.0:
            raise ValueError("enter_return_threshold must lie in [0, 1]")
        if not self.enter_return_threshold < self.exit_return_threshold <= 1.0:
            raise ValueError("exit_return_threshold must exceed enter_return_threshold")
        if self.minimum_dwell_steps < 0:
            raise ValueError("minimum_dwell_steps must be non-negative")

    def update(self, p_safe: float) -> bool:
        if not 0.0 <= p_safe <= 1.0:
            raise ValueError("p_safe must lie in [0, 1]")
        self._steps_in_state += 1
        if not self.returning and p_safe < self.enter_return_threshold:
            self.returning = True
            self._steps_in_state = 0
        elif (
            self.returning
            and not self.irreversible
            and self._steps_in_state >= self.minimum_dwell_steps
            and p_safe >= self.exit_return_threshold
        ):
            self.returning = False
            self._steps_in_state = 0
        return self.returning


class SequentialRiskPolicy:
    """Scores feasible actions while enforcing explicit chance constraints."""

    def __init__(
        self,
        safe_return_threshold: float = 0.95,
        minimum_reserve_wh: float = 5.0,
        weights: PolicyWeights | None = None,
    ) -> None:
        if not 0.0 <= safe_return_threshold <= 1.0:
            raise ValueError("safe_return_threshold must lie in [0, 1]")
        if minimum_reserve_wh < 0:
            raise ValueError("minimum_reserve_wh must be non-negative")
        self.safe_return_threshold = safe_return_threshold
        self.minimum_reserve_wh = minimum_reserve_wh
        self.weights = weights or PolicyWeights()

    def score(self, candidate: ActionEvaluation) -> ActionEvaluation:
        probabilities = (
            candidate.probability_safe_completion,
            candidate.probability_safe_return,
        )
        if any(not 0.0 <= probability <= 1.0 for probability in probabilities):
            raise ValueError("probabilities must lie in [0, 1]")
        if candidate.expected_energy_wh < 0 or candidate.residual_energy_variance_wh2 < 0:
            raise ValueError("energy and variance terms must be non-negative")

        terms = (
            candidate.mission_progress,
            candidate.expected_energy_wh,
            candidate.residual_energy_mean_wh,
            candidate.residual_energy_variance_wh2,
            candidate.wind_exposure,
            candidate.time_cost_s,
            candidate.recovery_value,
        )
        if not all(math.isfinite(term) for term in terms):
            raise ValueError("action evaluation terms must be finite")

        uncertainty = candidate.residual_energy_variance_wh2**0.5
        failure_risk = 1.0 - min(probabilities)
        value = (
            candidate.mission_progress
            - self.weights.energy * candidate.expected_energy_wh
            - self.weights.risk * failure_risk
            - self.weights.uncertainty * uncertainty
            + self.weights.reserve * candidate.residual_energy_mean_wh
            + self.weights.recoverability * candidate.recovery_value
        )

        emergency_action = candidate.action in {
            MissionAction.EMERGENCY_LAND,
            MissionAction.ABORT_MISSION,
        }
        feasible = candidate.safety_feasible
        if not emergency_action:
            feasible = feasible and candidate.residual_energy_mean_wh >= self.minimum_reserve_wh
        if candidate.action == MissionAction.CONTINUE_MISSION:
            feasible = feasible and candidate.probability_safe_return >= self.safe_return_threshold

        return ActionEvaluation(
            **{
                **candidate.__dict__,
                "safety_feasible": feasible,
                "score": value if feasible else float("-inf"),
            }
        )

    def select(self, candidates: list[ActionEvaluation]) -> ActionEvaluation:
        if not candidates:
            raise ValueError("At least one candidate action is required")
        scored = [self.score(c) for c in candidates]
        feasible = [c for c in scored if c.safety_feasible]
        if feasible:
            return max(feasible, key=lambda c: c.score)

        emergency_raw = [
            c
            for c in candidates
            if c.action in {MissionAction.EMERGENCY_LAND, MissionAction.ABORT_MISSION}
        ]
        if emergency_raw:
            # A recovery action must remain selectable when normal chance and
            # reserve constraints are already violated.
            return max(emergency_raw, key=lambda c: c.recovery_value)
        return max(scored, key=lambda c: c.score)
