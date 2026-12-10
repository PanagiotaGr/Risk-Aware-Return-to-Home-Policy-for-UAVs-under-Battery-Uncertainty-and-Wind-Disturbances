"""Verify the trace-driven adapter on analytical constant-energy fixtures."""

import pytest

from scripts.evaluate_amovfly_trace_closed_loop import energy_blocks, run_trial


def test_constant_power_blocks():
    assert energy_blocks(list(range(31)), [360.0] * 31) == pytest.approx([1.0] * 3)


def test_closed_loop_returns_before_depletion():
    result = run_trial([1.0] * 21, 12, "fixed", 0.1)
    assert result["reason"] == "completed"
    assert result["outbound_m"] == 400
    assert result["remaining_soc"] == pytest.approx(2 / 12)
    assert result["trigger_s"] == 50


def test_full_target_and_return():
    result = run_trial([0.5] * 21, 16, "point", 0.0)
    assert result["reason"] == "completed"
    assert result["outbound_m"] == 800
    assert result["remaining_soc"] == pytest.approx(6 / 16)
