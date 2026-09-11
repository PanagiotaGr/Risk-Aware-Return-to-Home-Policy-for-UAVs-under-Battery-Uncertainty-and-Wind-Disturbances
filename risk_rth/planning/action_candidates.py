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
    time_cost_s: float,
    wind_exposure: float,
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
        wind_exposure=wind_exposure,
        time_cost_s=time_cost_s,
        safety_feasible=assessment.estimate.ci_low > 0.0,
        recovery_value=recovery_value,
    )


def build_recovery_candidates(
    assessments: list[DestinationAssessment],
    battery: BatteryModel,
    estimated_soc: float,
    mission_progress: float,
    cruise_speed_mps: float,
) -> list[ActionEvaluation]:
    """Map destination risk estimates into executable supervisor actions.

    The current 2D simulator can faithfully execute continue, direct return,
    alternate landing, reduced-speed flight, hold, and emergency landing.
    Energy-optimal rerouting and altitude actions remain explicit future-model
    actions rather than being assigned fabricated dynamics here.
    """
    if cruise_speed_mps <= 0:
        raise ValueError("cruise_speed_mps must be positive")
    if not assessments:
        raise ValueError("assessments must not be empty")

    available = battery.available_energy_wh(estimated_soc)
    home = next((item for item in assessments if item.name == "home"), None)
    if home is None:
        raise ValueError("assessments must include home")

    home_time = home.mean_required_energy_wh / max(available, 1e-9)
    candidates = [
        ActionEvaluation(
            action=MissionAction.CONTINUE_MISSION,
            mission_progress=mission_progress + 1.0,
            expected_energy_wh=0.0,
            probability_safe_completion=home.estimate.p_safe,
            probability_safe_return=home.estimate.p_safe,
            residual_energy_mean_wh=available,
            residual_energy_variance_wh2=0.0,
            wind_exposure=0.0,
            time_cost_s=0.0,
            safety_feasible=True,
        ),
        _candidate(
            MissionAction.RETURN_HOME_DIRECT,
            home,
            available,
            mission_progress,
            home_time,
            0.0,
            recovery_value=home.estimate.ci_low,
        ),
        ActionEvaluation(
            action=MissionAction.REDUCE_SPEED,
            mission_progress=mission_progress + 0.25,
            expected_energy_wh=0.0,
            probability_safe_completion=home.estimate.p_safe,
            probability_safe_return=home.estimate.p_safe,
            residual_energy_mean_wh=available,
            residual_energy_variance_wh2=0.0,
            wind_exposure=0.0,
            time_cost_s=1.0,
            safety_feasible=True,
        ),
        ActionEvaluation(
            action=MissionAction.HOLD_POSITION,
            mission_progress=mission_progress,
            expected_energy_wh=0.0,
            probability_safe_completion=home.estimate.p_safe,
            probability_safe_return=home.estimate.p_safe,
            residual_energy_mean_wh=available,
            residual_energy_variance_wh2=0.0,
            wind_exposure=0.0,
            time_cost_s=1.0,
            safety_feasible=True,
        ),
    ]

    for assessment in assessments:
        if assessment.name == "home":
            continue
        candidates.append(
            _candidate(
                MissionAction.LAND_AT_ALTERNATE_SITE,
                assessment,
                available,
                mission_progress,
                assessment.mean_required_energy_wh / max(available, 1e-9),
                0.0,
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
