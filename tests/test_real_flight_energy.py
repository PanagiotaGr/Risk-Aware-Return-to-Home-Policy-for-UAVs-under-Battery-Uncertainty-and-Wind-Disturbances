"""Synthetic unit fixtures only; not real-flight evidence."""
import pytest

from risk_rth.energy.multirotor_power import MultirotorPowerModel
from scripts.validate_real_flight_energy import evaluate, integrate_wh, summarize_csv


def test_integrates_constant_power():
    assert integrate_wh([0.0, 3600.0], [100.0, 100.0]) == pytest.approx(100.0)


def test_rejects_nonmonotonic_time():
    with pytest.raises(ValueError):
        integrate_wh([0.0, 0.0], [10.0, 10.0])


def test_summarize_csv():
    csv = (
        "flight,route,time,wind_speed,battery_voltage,battery_current,payload\n"
        "1,R1,0,2,20,5,0\n"
        "1,R1,1,2,20,5,0\n"
    )
    result = summarize_csv(csv, MultirotorPowerModel(2.0, 0.5), 2.0)
    assert result["measured_wh"] == pytest.approx(100.0 / 3600.0)
    assert result["samples"] == 2


def test_disjoint_flight_ids_and_training_scale():
    flights = [
        {"flight": str(i), "measured_wh": 20.0, "baseline_wh": 10.0}
        for i in range(10)
    ]
    report = evaluate(flights, 42)
    assert not set(report["train_flight_ids"]) & set(report["test_flight_ids"])
    assert report["scale_fit_on_training_only"] == pytest.approx(2.0)
    assert report["calibrated_metrics"]["mae_wh"] == pytest.approx(0.0)
