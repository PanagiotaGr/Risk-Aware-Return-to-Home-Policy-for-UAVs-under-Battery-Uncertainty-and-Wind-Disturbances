import numpy as np
import pytest

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.uncertainty.step_energy import ReturnCase, StepEnergyRiskEstimator
from scripts.run_policy_benchmark import run_config


def test_step_energy_matches_deterministic_integration():
    estimator = StepEnergyRiskEstimator(n_samples=32, dt_s=0.5, speed_mps=6.0)
    position = np.array([19.0, 0.0])
    home = np.zeros(2)
    energy = EnergyModel()
    wind = WindModel(mean_xy_mps=(2.0, 0.0), std_mps=0)
    result = estimator.estimate(
        position, home, 0.5, BatteryModel(), wind, energy, np.random.default_rng(7)
    )
    case = ReturnCase((19.0, 0.0), (0.0, 0.0), 0.5, dt_s=0.5, speed_mps=6.0)
    expected = sum(
        energy.step_energy_wh(v, wind.deterministic(i * 0.5), 0.5)
        for i, v in enumerate(case.velocities())
    )
    np.testing.assert_allclose(result.required_energy_samples_wh, expected)


def test_destination_order_and_shared_samples():
    estimator = StepEnergyRiskEstimator(n_samples=64)
    position = np.array([100.0, 0.0])
    destinations = {"home": np.zeros(2), "copy": np.zeros(2), "near": position.copy()}

    def assess(sites):
        return estimator.estimate_destinations(
            position,
            sites,
            0.3,
            BatteryModel(),
            WindModel(),
            EnergyModel(),
            np.random.default_rng(8),
        )

    a = assess(destinations)
    b = assess(dict(reversed(list(destinations.items()))))
    for name in destinations:
        np.testing.assert_array_equal(
            a[name].required_energy_samples_wh, b[name].required_energy_samples_wh
        )
    np.testing.assert_array_equal(
        a["home"].required_energy_samples_wh, a["copy"].required_energy_samples_wh
    )
    assert a["near"].p_safe == 1.0
    assert a["near"].required_energy_samples_wh.sum() == 0.0


def test_route_limit():
    estimator = StepEnergyRiskEstimator(max_route_steps=1)
    with pytest.raises(ValueError, match="step limit"):
        estimator.estimate(
            np.array([100.0, 0.0]),
            np.zeros(2),
            0.5,
            BatteryModel(),
            WindModel(),
            EnergyModel(),
            np.random.default_rng(1),
        )


def test_closed_loop_benchmark_preserves_distinct_policy_names(tmp_path):
    cfg = tmp_path / "test.yaml"
    cfg.write_text(
        "simulation: {max_time_s: 30, target_xy_m: [80, 0]}\n"
        "policy: {mc_samples: 32, tau: 0.8}\n"
    )
    policies = ["sequential_risk_supervisor", "sequential_step_energy"]
    rows = run_config(cfg, policies, 1, tmp_path / "truth")
    assert [row.policy for row in rows] == policies
    assert rows[0].truth_sha256 == rows[1].truth_sha256
    assert all(row.truth_consumed_steps > 0 for row in rows)
