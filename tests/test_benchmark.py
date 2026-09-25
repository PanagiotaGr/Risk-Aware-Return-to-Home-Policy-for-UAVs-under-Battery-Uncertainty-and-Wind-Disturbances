from __future__ import annotations

import math

from risk_rth.evaluation.benchmark import last_pre_return_probability, make_trial_record
from risk_rth.models.state import SimulationResult


def _result(history: list[dict[str, float]]) -> SimulationResult:
    return SimulationResult(
        policy_name="risk_aware_mc",
        success=True,
        unsafe_failure=False,
        early_return=True,
        remaining_soc=0.2,
        distance_completed_m=120.0,
        rth_trigger_time_s=12.0,
        history=history,
    )


def test_last_pre_return_probability_ignores_nan_values() -> None:
    result = _result(
        [
            {"p_safe": 0.98},
            {"p_safe": 0.91},
            {"p_safe": float("nan")},
        ]
    )
    assert last_pre_return_probability(result) == 0.91


def test_last_pre_return_probability_returns_none_without_estimates() -> None:
    result = _result([{"p_safe": float("nan")}])
    assert last_pre_return_probability(result) is None


def test_trial_record_uses_long_form_schema_and_blank_missing_values() -> None:
    result = SimulationResult(
        policy_name="fixed_battery_threshold",
        success=False,
        unsafe_failure=True,
        early_return=False,
        remaining_soc=0.0,
        distance_completed_m=300.0,
        rth_trigger_time_s=None,
        history=[{"p_safe": math.nan}],
    )
    record = make_trial_record("headwind", 11, result)
    row = record.as_csv_row()

    assert row["scenario"] == "headwind"
    assert row["seed"] == 11
    assert row["policy"] == "fixed_battery_threshold"
    assert row["mission_completed"] is False
    assert row["planned_recovery"] is False
    assert row["controlled_emergency"] is False
    assert row["recovery_destination"] == ""
    assert row["predicted_safe_probability"] == ""
    assert row["rth_trigger_time_s"] == ""



def test_trial_record_distinguishes_mission_completion_from_recovery() -> None:
    mission = SimulationResult(
        policy_name="risk_aware_mc",
        success=True,
        unsafe_failure=False,
        early_return=False,
        remaining_soc=0.4,
        distance_completed_m=600.0,
        rth_trigger_time_s=None,
        history=[],
    )
    recovery = SimulationResult(
        policy_name="risk_aware_multi_destination",
        success=True,
        unsafe_failure=False,
        early_return=True,
        remaining_soc=0.25,
        distance_completed_m=320.0,
        rth_trigger_time_s=40.0,
        history=[
            {
                "p_safe": 0.7,
                "alternate_landing": 1.0,
                "returning_home": 0.0,
            }
        ],
    )

    mission_record = make_trial_record("nominal", 1, mission)
    recovery_record = make_trial_record("nominal", 1, recovery)

    assert mission_record.mission_completed
    assert not mission_record.planned_recovery
    assert mission_record.recovery_destination is None

    assert not recovery_record.mission_completed
    assert recovery_record.planned_recovery
    assert recovery_record.recovery_destination == "alternate"


def test_trial_record_identifies_controlled_emergency() -> None:
    result = SimulationResult(
        policy_name="sequential_risk_supervisor",
        success=False,
        unsafe_failure=False,
        early_return=True,
        remaining_soc=0.05,
        distance_completed_m=200.0,
        rth_trigger_time_s=25.0,
        history=[
            {
                "p_safe": 0.1,
                "action": "EMERGENCY_LAND",
                "destination": "emergency_site",
            }
        ],
    )

    record = make_trial_record("joint_mismatch", 9, result)

    assert not record.mission_completed
    assert not record.planned_recovery
    assert record.controlled_emergency
    assert record.recovery_destination == "emergency_site"
