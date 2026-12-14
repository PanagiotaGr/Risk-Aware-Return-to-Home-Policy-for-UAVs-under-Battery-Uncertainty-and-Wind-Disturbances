import pytest

from scripts.evaluate_amovfly_battery_forecast import forecast, predict


def test_forecast_clipping():
    result = predict(0.01, 100, 0.02, 100, 0.25)
    assert result == {"persistence": 0.01, "current": 0.0, "smoothed": 0.0}


def test_constant_indicator_zero_current():
    rows = [(float(t), 12.0, 0.0, 0.5, 0.0 if t < 6 else 6.0) for t in range(90)]
    errors = forecast(rows, 0.25)
    assert len(errors["current"]) == 2
    for values in errors.values():
        assert values == pytest.approx([0.0, 0.0])
