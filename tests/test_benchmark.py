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
    assert row["predicted_safe_probability"] == ""
    assert row["rth_trigger_time_s"] == ""


def test_trial_record_exports_termination_reason() -> None:
    result = SimulationResult(
        policy_name="sequential_risk_supervisor",
        success=False,
        unsafe_failure=False,
        early_return=False,
        remaining_soc=0.6,
        distance_completed_m=8.0,
        rth_trigger_time_s=None,
        history=[],
        termination_reason="timeout",
    )
    row = make_trial_record("nominal", 42, result).as_csv_row()
    assert row["termination_reason"] == "timeout"
    assert row["unsafe_failure"] is False
