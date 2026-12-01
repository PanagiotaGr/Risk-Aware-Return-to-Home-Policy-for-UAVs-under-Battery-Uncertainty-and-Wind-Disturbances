"""Regression tests: reaching the time horizon is not battery depletion."""

from __future__ import annotations

import unittest

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.sequential_policy import ActionEvaluation, MissionAction
from risk_rth.planning.supervisor import SupervisorDecision
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


class NeverReturnPolicy:
    name = "never_return_test"

    def should_return(self, *_args):
        return False, None


class AlwaysContinueSupervisor:
    def decide(self, **_kwargs):
        return SupervisorDecision(
            evaluation=ActionEvaluation(
                action=MissionAction.CONTINUE_MISSION,
                mission_progress=0.0,
                expected_energy_wh=0.0,
                probability_safe_completion=1.0,
                probability_safe_return=1.0,
                residual_energy_mean_wh=100.0,
                residual_energy_variance_wh2=0.0,
                wind_exposure=0.0,
                time_cost_s=0.0,
                safety_feasible=True,
            )
        )


class AlwaysEmergencyLandSupervisor:
    def decide(self, **_kwargs):
        return SupervisorDecision(
            evaluation=ActionEvaluation(
                action=MissionAction.EMERGENCY_LAND,
                mission_progress=0.0,
                expected_energy_wh=0.0,
                probability_safe_completion=0.0,
                probability_safe_return=0.0,
                residual_energy_mean_wh=100.0,
                residual_energy_variance_wh2=0.0,
                wind_exposure=0.0,
                time_cost_s=0.0,
                safety_feasible=True,
            )
        )


class TimeoutClassificationTests(unittest.TestCase):
    def make_simulator(self):
        return MissionSimulator2D(
            SimulatorConfig(target_xy_m=(10000.0, 0.0), max_time_s=1.0),
            BatteryModel(capacity_wh=1000.0, soc_noise_std=0.0),
            WindModel(std_mps=0.0),
            EnergyModel(base_wh_per_m=0.001),
            seed=5,
        )

    def assert_incomplete_not_unsafe(self, result):
        self.assertFalse(result.success)
        self.assertFalse(result.unsafe_failure)
        self.assertGreater(result.remaining_soc, 0.0)
        self.assertEqual(result.termination_reason, "timeout")

    def test_legacy_timeout_is_not_energy_failure(self):
        simulator = self.make_simulator()
        result = simulator.run(NeverReturnPolicy())
        self.assert_incomplete_not_unsafe(result)

    def test_recovery_timeout_is_not_energy_failure(self):
        selector = RiskAwareDestinationSelector(
            minimum_safe_probability=0.8,
            estimator=MonteCarloRiskEstimator(n_samples=64),
        )
        simulator = self.make_simulator()
        result = simulator.run_risk_aware_recovery(selector)
        self.assert_incomplete_not_unsafe(result)

    def test_legacy_controller_does_not_overshoot_target(self):
        simulator = MissionSimulator2D(
            SimulatorConfig(
                target_xy_m=(10.0, 0.0),
                landing_radius_m=0.5,
                max_time_s=6.0,
            ),
            BatteryModel(capacity_wh=1000.0, soc_noise_std=0.0),
            WindModel(std_mps=0.0),
            EnergyModel(base_wh_per_m=0.001),
            seed=5,
        )
        result = simulator.run(NeverReturnPolicy())
        self.assertTrue(result.success)
        self.assertEqual(result.termination_reason, "completed")
        self.assertAlmostEqual(result.distance_completed_m, 10.0)

    def test_emergency_landing_is_distinct_from_normal_completion(self):
        result = self.make_simulator().run_supervised(AlwaysEmergencyLandSupervisor())
        self.assertEqual(result.termination_reason, "emergency_landing")
        self.assertFalse(result.success)
        self.assertFalse(result.unsafe_failure)
        self.assertTrue(result.early_return)
        self.assertEqual(result.history[-1]["action"], MissionAction.EMERGENCY_LAND.value)

    def test_sequential_timeout_is_not_energy_failure(self):
        simulator = self.make_simulator()
        result = simulator.run_supervised(AlwaysContinueSupervisor())
        self.assert_incomplete_not_unsafe(result)


if __name__ == "__main__":
    unittest.main()
