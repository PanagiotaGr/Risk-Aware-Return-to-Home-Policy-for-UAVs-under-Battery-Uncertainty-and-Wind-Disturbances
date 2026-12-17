"""Build model-conditional candidates for the sequential mission supervisor."""

from __future__ import annotations

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.planning.destination_selection import DestinationAssessment
from risk_rth.planning.sequential_policy import ActionEvaluation, MissionAction


def _candidate(
    action: MissionAction,
    assessment: DestinationAssessment,
    available_energy_wh: float,
    mission_progress: float,
    recovery_value: float = 0.0,
) -> ActionEvaluation:
    required = assessment.mean_required_energy_wh
    residual = max(0.0, available_energy_wh - required)
    variance = float(np.var(assessment.estimate.required_energy_samples_wh))
    return ActionEvaluation(
        action=action,
        mission_progress=mission_progress,
        expected_energy_wh=required,
        probability_safe_completion=assessment.estimate.p_safe,
        probability_safe_return=assessment.estimate.p_safe,
        residual_energy_mean_wh=residual,
        residual_energy_variance_wh2=variance,
        wind_exposure=0.0,
        time_cost_s=0.0,
        safety_feasible=assessment.estimate.ci_low > 0.0,
        recovery_value=recovery_value,
        destination_name=assessment.name,
    )


def build_recovery_candidates(
    assessments: list[DestinationAssessment],
    battery: BatteryModel,
    estimated_soc: float,
    mission_progress: float,
    safe_return_threshold: float,
    continuation_buffer_wh: float | None = None,
    minimum_reserve_wh: float = 0.0,
    score_return_residual: bool = True,
) -> list[ActionEvaluation]:
    """Map shared-sample destination estimates into executable actions.

    Continue, reduced-speed flight and hold are permitted only while the lower
    confidence bound for home satisfies the configured chance constraint.
    Recovery actions use their destination-specific risk estimate. Actions that
    require unmodelled altitude or route dynamics are intentionally excluded.
    """
    if not 0.0 <= safe_return_threshold <= 1.0:
        raise ValueError("safe_return_threshold must lie in [0, 1]")
    if not assessments:
        raise ValueError("assessments must not be empty")

    available = battery.available_energy_wh(estimated_soc)
    home = next((item for item in assessments if item.name == "home"), None)
    if home is None:
        raise ValueError("assessments must include home")
    normal_flight_safe = home.estimate.ci_low >= safe_return_threshold
    normal_residual = available
    if continuation_buffer_wh is not None:
        # Reserve modeled return energy before permitting further flight.
        normal_residual = available - home.mean_required_energy_wh
        normal_flight_safe = normal_flight_safe and (
            normal_residual >= minimum_reserve_wh + continuation_buffer_wh
        )
        normal_residual = max(0.0, normal_residual) if score_return_residual else available

    candidates = [
        ActionEvaluation(
            action=MissionAction.CONTINUE_MISSION,
            mission_progress=mission_progress + 1.0,
            expected_energy_wh=0.0,
            probability_safe_completion=home.estimate.p_safe,
            probability_safe_return=home.estimate.p_safe,
            residual_energy_mean_wh=normal_residual,
            residual_energy_variance_wh2=0.0,
            wind_exposure=0.0,
            time_cost_s=0.0,
            safety_feasible=normal_flight_safe,
        ),
        _candidate(
            MissionAction.RETURN_HOME_DIRECT,
            home,
            available,
            mission_progress,
            recovery_value=home.estimate.ci_low,
        ),
        ActionEvaluation(
            action=MissionAction.REDUCE_SPEED,
            mission_progress=mission_progress + 0.25,
            expected_energy_wh=0.0,
            probability_safe_completion=home.estimate.p_safe,
            probability_safe_return=home.estimate.p_safe,
            residual_energy_mean_wh=normal_residual,
            residual_energy_variance_wh2=0.0,
            wind_exposure=0.0,
            time_cost_s=1.0,
            safety_feasible=normal_flight_safe,
        ),
        ActionEvaluation(
            action=MissionAction.HOLD_POSITION,
            mission_progress=mission_progress,
            expected_energy_wh=0.0,
            probability_safe_completion=home.estimate.p_safe,
            probability_safe_return=home.estimate.p_safe,
            residual_energy_mean_wh=normal_residual,
            residual_energy_variance_wh2=0.0,
            wind_exposure=0.0,
            time_cost_s=1.0,
            safety_feasible=normal_flight_safe,
        ),
    ]

    for assessment in assessments:
        if assessment.name != "home":
            candidates.append(
                _candidate(
                    MissionAction.LAND_AT_ALTERNATE_SITE,
                    assessment,
                    available,
                    mission_progress,
                    recovery_value=assessment.estimate.ci_low,
                )
            )

    candidates.append(
        ActionEvaluation(
            action=MissionAction.EMERGENCY_LAND,
            mission_progress=mission_progress,
            expected_energy_wh=0.0,
            probability_safe_completion=1.0,
            probability_safe_return=0.0,
            residual_energy_mean_wh=available,
            residual_energy_variance_wh2=0.0,
            wind_exposure=0.0,
            time_cost_s=0.0,
            safety_feasible=available <= battery.capacity_wh * 0.03,
            recovery_value=1.0,
        )
    )
    return candidates
