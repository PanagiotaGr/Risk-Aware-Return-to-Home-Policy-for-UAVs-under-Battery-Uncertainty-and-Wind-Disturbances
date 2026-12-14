import pytest

from scripts.replay_measured_wind import power, trial


def test_calm_policy_equivalence():
    a = trial([0.0] * 120, 1, 14, "calm_margin")
    b = trial([0.0] * 120, -1, 14, "wind_margin")
    assert a["reason"] == b["reason"]
    assert a["outbound_m"] == b["outbound_m"]
    assert a["remaining_wh"] == pytest.approx(b["remaining_wh"])


def test_directional_power():
    assert power(11) > power(8) > power(5)


def test_no_future_wind_in_first_decision():
    a = trial([2.0] * 120, 1, 0.1, "wind_margin")
    b = trial([2.0] + [7.0] * 119, 1, 0.1, "wind_margin")
    assert a["trigger_s"] == b["trigger_s"] == 0
    assert a["outbound_m"] == b["outbound_m"] == 0


def test_target_and_budget_bound():
    a = trial([0.0] * 120, 1, 18, "wind_margin")
    assert a["reason"] == "returned_with_reserve"
    assert a["outbound_m"] == 480
    assert a["remaining_wh"] == pytest.approx(18 - 120 * power(8) / 3600)


def test_invalid_trace():
    with pytest.raises(ValueError):
        trial([0.0] * 119, 1, 14, "wind_margin")
