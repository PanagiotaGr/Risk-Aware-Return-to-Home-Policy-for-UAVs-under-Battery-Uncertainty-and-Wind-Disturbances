"""Check analytical cases for the causal 10-second forecasts."""

import pytest

from scripts.evaluate_amovfly_causal_forecast import forecast_errors


def test_constant_power():
    a, b = forecast_errors(list(range(41)), [360.0] * 41)
    assert a == pytest.approx([0.0] * 3)
    assert b == pytest.approx([0.0] * 3)


def test_linear_power():
    t = list(range(41))
    a, b = forecast_errors(t, [360.0 + 3.6 * v for v in t])
    assert a == pytest.approx([-0.05] * 3)
    assert b == pytest.approx([-0.1] * 3)


def test_repeated_timestamps_rejected():
    with pytest.raises(ValueError, match="strictly increase"):
        forecast_errors([0, 1, 1, 2], [360] * 4)
