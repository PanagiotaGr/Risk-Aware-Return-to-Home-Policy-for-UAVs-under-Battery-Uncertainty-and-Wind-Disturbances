import numpy as np
import pytest

from risk_rth.evaluation.matched_return import ReturnCase, evaluate_case, route_energy
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from scripts.evaluate_matched_return import experiment


def test_vectorized_route_equals_scalar_integration():
    case = ReturnCase((19.0, 0.0), (0.0, 0.0), 0.5)
    velocities = case.velocities()
    wind = np.array([[1.0, 2.0], [2.0, 3.0], [3.0, 4.0]])
    energy = EnergyModel()
    assert len(velocities) == 3
    assert np.sum(velocities[:, 0]) == pytest.approx(-19.0)
    expected = sum(energy.step_energy_wh(v, w, 1.0) for v, w in zip(velocities, wind))
    assert route_energy(velocities, wind, 1.0, energy) == pytest.approx(expected)


def test_same_event_and_truth_independent_of_mc_sample_count():
    case = ReturnCase((200.0, 0.0), (0.0, 0.0), 0.3)
    args = (case, BatteryModel(capacity_wh=30), WindModel(), EnergyModel(), 15)
    a = evaluate_case(*args, samples=32)
    b = evaluate_case(*args, samples=128)
    for key in ("truth_wind_sha256", "required_wh", "available_wh", "reserve_event"):
        assert a[key] == b[key]
    assert a["reserve_event"] == (a["required_wh"] <= a["available_wh"])


def test_zero_distance_and_deterministic_failure():
    battery = BatteryModel(capacity_wh=10, soc_noise_std=0)
    wind = WindModel(std_mps=0)
    energy = EnergyModel()
    zero = evaluate_case(ReturnCase((0, 0), (0, 0), 0.5), battery, wind, energy, 3)
    assert zero["reserve_event"] and zero["route_p"] == 1
    failure = evaluate_case(ReturnCase((400, 0), (0, 0), 0.1), battery, wind, energy, 3)
    assert not failure["reserve_event"] and failure["route_p"] == 0


def test_grid_keeps_all_outcomes_and_unique_seeds():
    result = experiment(1, 16, 41000)
    rows = result["trials"]
    assert len(rows) == len({row["seed"] for row in rows}) == 36
    assert result["metrics"]["overall"]["route_p"]["n"] == 36
    assert {row["reserve_event"] for row in rows} == {True, False}
