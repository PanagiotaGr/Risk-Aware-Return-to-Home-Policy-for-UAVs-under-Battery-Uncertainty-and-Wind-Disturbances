import pytest

from scripts.evaluate_joint_empirical_margin import empirical_margin, trial


def test_margin_nearest_rank():
    assert empirical_margin(list(range(20))) == 18
    assert empirical_margin([-0.2, -0.1]) == 0
    with pytest.raises(ValueError):
        empirical_margin([])


def test_margin_changes_only_decision_not_true_budget():
    wind = [0.0] * 120
    point, point_distance = trial(wind, 1, 14, 0.5, 1, "wind_point")
    robust, robust_distance = trial(wind, 1, 14, 0.5, 1, "wind_empirical_margin")
    assert robust == "returned_with_reserve"
    assert robust_distance <= point_distance
    assert point in ("returned_with_reserve", "reserve_violation")


def test_depleted_not_reported_as_return():
    reason, _ = trial([0.0] * 120, 1, 0.01, 100, 0, "wind_point")
    assert reason == "depleted"
