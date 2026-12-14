import pytest

from scripts.evaluate_amovfly_battery_indicator import fit, summarize


def test_charge_and_energy():
    rows = [(0.0, 10.0, 0.0, 0.9, 0.0)]
    rows += [(float(t), 10.0, 2.0, 0.9, 0.0) for t in range(1, 6)]
    rows += [(6.0, 10.0, 2.0, 0.8, 6.0), (7.0, 10.0, 2.0, 0.7, 6.0)]
    result = summarize(rows)
    assert result["charge_ah"] == pytest.approx(2 / 3600)
    assert result["energy_wh"] == pytest.approx(20 / 3600)
    assert result["observed_drop"] == pytest.approx(0.1)


def test_train_only_fit():
    rows = [{"charge_ah": 1.0, "observed_drop": 0.2}]
    assert fit(rows) == pytest.approx(0.2)


def test_reject_empty_fit():
    with pytest.raises(ValueError):
        fit([])
