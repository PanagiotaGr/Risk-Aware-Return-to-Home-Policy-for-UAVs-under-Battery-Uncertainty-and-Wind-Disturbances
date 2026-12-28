from dataclasses import replace

import pytest

from risk_rth.evaluation.matched_return import ReturnCase, evaluate_case
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel


def test_truth_mismatch_does_not_change_forecasts():
    battery = BatteryModel(capacity_wh=30, soc_noise_std=0)
    wind = WindModel(std_mps=0)
    energy = EnergyModel()
    case = ReturnCase((100.0, 0.0), (0.0, 0.0), 0.2)
    args = (case, battery, wind, energy, 42)
    nominal = evaluate_case(*args, samples=32)
    explicit = evaluate_case(
        *args, samples=32, truth_battery=battery, truth_wind=wind, truth_energy=energy
    )
    assert nominal == explicit
    stressed = evaluate_case(
        *args,
        samples=32,
        truth_battery=replace(battery, capacity_wh=15),
        truth_wind=replace(wind, mean_xy_mps=(3.0, 0.0)),
        truth_energy=replace(energy, base_wh_per_m=energy.base_wh_per_m * 1.3),
    )
    for key in ("legacy_p", "route_p", "legacy_ci_low", "route_ci_low"):
        assert stressed[key] == nominal[key]
    assert stressed["available_wh"] == pytest.approx(nominal["available_wh"] / 2)
    assert stressed["required_wh"] > nominal["required_wh"]
    assert nominal["reserve_event"]
    assert not stressed["reserve_event"]
