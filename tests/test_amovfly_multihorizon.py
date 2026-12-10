"""Analytical and causality checks for multi-horizon persistence."""

import pytest

from scripts.evaluate_amovfly_multihorizon import forecasts


@pytest.mark.parametrize("horizon", [5, 10, 20, 30])
def test_constant_power(horizon):
    results = list(forecasts(list(range(101)), [360.0] * 101, horizon))
    assert results
    for _, actual, estimates in results:
        assert actual == pytest.approx(horizon / 10)
        assert list(estimates.values()) == pytest.approx([actual] * 3)


def test_future_power_does_not_change_first_prediction():
    t = list(range(41))
    p = [360.0] * 41
    changed = p[:11] + [720.0] * 30
    first = next(forecasts(t, p, 10))
    second = next(forecasts(t, changed, 10))
    assert first[0] == second[0] == 10
    assert first[2] == second[2]
    assert first[1] != second[1]


def test_nonincreasing_time_rejected():
    with pytest.raises(ValueError, match="strictly increase"):
        list(forecasts([0, 1, 1, 2], [360] * 4, 10))
