"""Verify the offline budget replay and causal cold start."""

import pytest

from scripts.evaluate_amovfly_adaptive_budget import evaluate_records, probability


def test_empirical_probability():
    assert probability([-1.0, 0.0, 1.0], 0.0) == pytest.approx(2 / 3)


def test_current_target_not_used_in_probability():
    cal = dict(path="a", date="2024-11-01", errors=[0.0] * 30)
    later = dict(path="b", date="2024-11-22", errors=[0.0] * 20 + [1.0])
    result = evaluate_records([cal, later])
    zero = result["by_margin"][0]
    assert zero["adaptive"]["triggers"] == 0
    assert zero["adaptive"]["continue_with_shortfall"] == 1
    assert zero["adaptive"]["brier"] == pytest.approx(1 / 21)


def test_history_resets_and_point_rule():
    cal = dict(path="a", date="2024-11-01", errors=[0.0] * 30)
    b = dict(path="b", date="2024-11-22", errors=[1.0] * 21)
    c = dict(path="c", date="2024-11-23", errors=[0.0])
    result = evaluate_records([cal, b, c])
    zero = result["by_margin"][0]
    assert zero["adaptive"]["triggers"] == 1
    assert zero["adaptive"]["trigger_with_sufficient_energy"] == 0
    assert zero["point"]["triggers"] == 0
    assert result["test_windows"] == 22
