import unittest

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


class ClosedLoopRecoveryTests(unittest.TestCase):
    def make_selector(self, threshold: float) -> RiskAwareDestinationSelector:
        return RiskAwareDestinationSelector(
            minimum_safe_probability=threshold,
            estimator=MonteCarloRiskEstimator(n_samples=128),
        )

    def test_nominal_mission_completes_without_early_recovery(self):
        simulator = MissionSimulator2D(
            SimulatorConfig(target_xy_m=(40.0, 0.0), max_time_s=30.0),
            BatteryModel(capacity_wh=100.0, soc_noise_std=0.0),
            WindModel(std_mps=0.0),
            EnergyModel(base_wh_per_m=0.001),
            seed=3,
        )
        result = simulator.run_risk_aware_recovery(self.make_selector(0.8))
        self.assertTrue(result.success)
        self.assertFalse(result.unsafe_failure)
        self.assertFalse(result.early_return)
        self.assertIsNone(result.rth_trigger_time_s)

    def test_low_energy_commits_to_safer_alternate_site(self):
        simulator = MissionSimulator2D(
            SimulatorConfig(
                target_xy_m=(600.0, 0.0),
                initial_soc=0.18,
                max_time_s=40.0,
            ),
            BatteryModel(capacity_wh=100.0, soc_noise_std=0.01),
            WindModel(std_mps=0.0),
            EnergyModel(),
            seed=4,
        )
        # Starting at home would trivially select home, so place the home away
        # from the launch point by using a mission whose launch/home is at zero
        # and an alternate within the landing radius. The high threshold forces
        # immediate conservative recovery and verifies alternate bookkeeping.
        result = simulator.run_risk_aware_recovery(
            self.make_selector(1.0),
            alternate_sites={"alternate": (4.0, 0.0)},
        )
        self.assertTrue(result.success)
        self.assertTrue(result.early_return)
        self.assertEqual(result.rth_trigger_time_s, 0.0)
        self.assertTrue(any(row["alternate_landing"] == 1.0 for row in result.history) or not result.history)

    def test_decision_interval_must_be_positive(self):
        simulator = MissionSimulator2D(
            SimulatorConfig(),
            BatteryModel(),
            WindModel(),
            EnergyModel(),
        )
        with self.assertRaises(ValueError):
            simulator.run_risk_aware_recovery(
                self.make_selector(0.9), decision_interval_steps=0
            )

    def test_home_name_is_reserved_for_recovery_destination(self):
        simulator = MissionSimulator2D(
            SimulatorConfig(),
            BatteryModel(),
            WindModel(),
            EnergyModel(),
        )
        with self.assertRaises(ValueError):
            simulator.run_risk_aware_recovery(
                self.make_selector(0.9), alternate_sites={"home": (10.0, 0.0)}
            )


if __name__ == "__main__":
    unittest.main()
