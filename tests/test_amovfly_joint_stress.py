"""Checks of factorial trace stress and baseline compatibility."""

import pytest

from scripts import evaluate_amovfly_joint_stress as joint
from scripts import evaluate_amovfly_trace_closed_loop as pilot
from scripts import evaluate_amovfly_trace_monte_carlo as mc


def test_directional_headwind_penalty():
    assert joint.wind_multiplier(3, False) == 1
    assert joint.wind_multiplier(3, True) == pytest.approx(1.24)
    assert joint.wind_multiplier(-3, False) == pytest.approx(1.24)
    assert joint.wind_multiplier(-3, True) == 1


@pytest.mark.parametrize("mode", pilot.MODES)
@pytest.mark.parametrize("capacity", [8.0, 12.0, 16.0])
def test_baseline_matches_pilot(mode, capacity):
    blocks = [0.51 + 0.02 * (i % 3) for i in range(mc.WINDOW)]
    expected = pilot.run_trial(blocks, capacity, mode, 0.035)
    actual = joint.run_trial(blocks, capacity, mode, 0.035)
    assert actual["reason"] == expected["reason"]
    assert actual["outbound_m"] == expected["outbound_m"]


def test_latent_battery_deficit():
    blocks = [0.5] * mc.WINDOW
    assert joint.run_trial(blocks, 11, "point", 0)["reason"] == "completed"
    assert joint.run_trial(blocks, 11, "point", 0, health=0.85)["reason"] == "energy_depleted"


def test_unobserved_return_headwind():
    blocks = [0.5] * mc.WINDOW
    assert joint.run_trial(blocks, 11, "point", 0)["reason"] == "completed"
    assert joint.run_trial(blocks, 11, "point", 0, wind_x=3)["reason"] == "energy_depleted"


def test_factorial_baseline_and_reproducibility():
    records = [
        {"path": "cal", "date": "2024-01-01", "blocks": [0.5] * 25},
        {"path": "a", "date": "2024-12-01", "blocks": [0.5] * 24},
    ]
    baseline = mc.evaluate_records(records, draws=5, seed=7)
    result = joint.evaluate_records(records, draws=5, seed=7, stress_seed=8)
    assert result == joint.evaluate_records(records, draws=5, seed=7, stress_seed=8)
    assert result["conditions"]["baseline"]["overall"] == baseline["overall"]
    for condition in joint.CONDITIONS:
        for mode in pilot.MODES:
            row = result["conditions"][condition]["overall"][mode]
            assert row["n"] == 5
            assert row["completed"] + row["depleted"] + row["timeout"] == 5
