import unittest

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import (
    NearestAlternateDestinationSelector,
    RiskAwareDestinationSelector,
)
from risk_rth.planning.sequential_policy import ReturnDecisionGuard
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


class ResearchSafetyInvariantTests(unittest.TestCase):
    def test_zero_distance_requires_zero_energy(self):
        model = EnergyModel()
        point = np.array([10.0, -4.0])
        energy = model.required_energy_wh(point, point, np.array([8.0, 2.0]))
        self.assertEqual(energy, 0.0)

    def test_headwind_does_not_reduce_return_energy(self):
        model = EnergyModel()
        position = np.array([100.0, 0.0])
        home = np.array([0.0, 0.0])
        calm = model.required_energy_wh(position, home, np.array([0.0, 0.0]))
        headwind = model.required_energy_wh(position, home, np.array([5.0, 0.0]))
        stronger_headwind = model.required_energy_wh(position, home, np.array([10.0, 0.0]))
        self.assertGreaterEqual(headwind, calm)
        self.assertGreaterEqual(stronger_headwind, headwind)

    def test_battery_soc_remains_bounded_and_energy_nonnegative(self):
        battery = BatteryModel(capacity_wh=100.0, health=0.8)
        self.assertEqual(battery.drain_soc(1.5, 0.0), 1.0)
        self.assertEqual(battery.drain_soc(-0.2, 0.0), 0.0)
        self.assertGreaterEqual(battery.available_energy_wh(-1.0), 0.0)
        with self.assertRaises(ValueError):
            battery.drain_soc(0.5, -1.0)

    def test_monte_carlo_is_reproducible_for_identical_seed(self):
        estimator = MonteCarloRiskEstimator(n_samples=128)
        battery = BatteryModel(soc_noise_std=0.03)
        wind = WindModel(mean_xy_mps=(2.0, 0.0), std_mps=1.0)
        energy = EnergyModel()
        position = np.array([400.0, 0.0])
        home = np.array([0.0, 0.0])

        first = estimator.estimate(
            position, home, 0.5, battery, wind, energy, np.random.default_rng(7)
        )
        second = estimator.estimate(
            position, home, 0.5, battery, wind, energy, np.random.default_rng(7)
        )
        self.assertEqual(first.p_safe, second.p_safe)
        self.assertEqual(first.ci_low, second.ci_low)
        self.assertEqual(first.ci_high, second.ci_high)
        np.testing.assert_array_equal(
            first.required_energy_samples_wh, second.required_energy_samples_wh
        )

    def test_wilson_interval_is_non_degenerate_at_probability_one(self):
        estimator = MonteCarloRiskEstimator(n_samples=64)
        result = estimator.estimate(
            np.array([1.0, 0.0]),
            np.array([0.0, 0.0]),
            1.0,
            BatteryModel(soc_noise_std=0.0),
            WindModel(std_mps=0.0),
            EnergyModel(base_wh_per_m=0.001),
            np.random.default_rng(1),
        )
        self.assertEqual(result.p_safe, 1.0)
        self.assertLess(result.ci_low, 1.0)
        self.assertEqual(result.ci_high, 1.0)

    def test_destination_selector_prefers_safer_nearby_site(self):
        selector = RiskAwareDestinationSelector(
            minimum_safe_probability=0.8,
            estimator=MonteCarloRiskEstimator(n_samples=128),
        )
        assessments = selector.assess(
            position=np.array([500.0, 0.0]),
            destinations={
                "home": np.array([0.0, 0.0]),
                "alternate": np.array([450.0, 0.0]),
            },
            estimated_soc=0.18,
            battery=BatteryModel(soc_noise_std=0.01),
            wind=WindModel(std_mps=0.0),
            energy=EnergyModel(),
            rng=np.random.default_rng(4),
        )
        selected = selector.select(assessments)
        self.assertEqual(selected.name, "alternate")

    def test_nearest_alternate_baseline_uses_geometry_not_risk_ranking(self):
        selector = NearestAlternateDestinationSelector(
            minimum_safe_probability=0.95,
            estimator=MonteCarloRiskEstimator(n_samples=64),
        )
        position = np.array([500.0, 0.0])
        assessments = selector.assess(
            position=position,
            destinations={
                "home": np.array([0.0, 0.0]),
                "near": np.array([490.0, 0.0]),
                "far": np.array([300.0, 0.0]),
            },
            estimated_soc=0.3,
            battery=BatteryModel(soc_noise_std=0.0),
            wind=WindModel(std_mps=0.0),
            energy=EnergyModel(),
            rng=np.random.default_rng(5),
        )
        selected = selector.select(assessments, position=position)
        self.assertEqual(selected.name, "near")

    def test_hysteresis_prevents_probability_chatter(self):
        guard = ReturnDecisionGuard(
            enter_return_threshold=0.95,
            exit_return_threshold=0.98,
            minimum_dwell_steps=2,
            irreversible=False,
        )
        self.assertFalse(guard.update(0.96))
        self.assertTrue(guard.update(0.94))
        self.assertTrue(guard.update(0.96))
        self.assertFalse(guard.update(0.99))

    def test_invalid_physical_parameters_are_rejected(self):
        with self.assertRaises(ValueError):
            BatteryModel(capacity_wh=0.0)
        with self.assertRaises(ValueError):
            WindModel(std_mps=-0.1)
        with self.assertRaises(ValueError):
            EnergyModel(safety_factor=0.9)
        with self.assertRaises(ValueError):
            MonteCarloRiskEstimator(n_samples=0)


if __name__ == "__main__":
    unittest.main()
