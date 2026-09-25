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
                max_time_s=60.0,
            ),
            BatteryModel(capacity_wh=10.0, soc_noise_std=0.01),
            WindModel(std_mps=0.0),
            EnergyModel(),
            seed=4,
        )
        # The aircraft first makes mission progress. As the home-return lower
        # confidence bound falls, the nearby alternate becomes the safer
        # recovery destination and the commitment is recorded in the trace.
        result = simulator.run_risk_aware_recovery(
            self.make_selector(0.95),
            alternate_sites={"alternate": (40.0, 0.0)},
        )
        self.assertTrue(result.success)
        self.assertTrue(result.early_return)
        self.assertIsNotNone(result.rth_trigger_time_s)
        self.assertGreater(result.rth_trigger_time_s, 0.0)
        self.assertTrue(any(row["alternate_landing"] == 1.0 for row in result.history))
        self.assertTrue(any(row.get("destination") == "alternate" for row in result.history))

    def test_belief_model_can_differ_from_simulator_truth(self):
        config = SimulatorConfig(
            target_xy_m=(400.0, 0.0),
            initial_soc=0.50,
            max_time_s=120.0,
        )
        battery = BatteryModel(capacity_wh=100.0, soc_noise_std=0.0)
        wind = WindModel(std_mps=0.0)
        truth_energy = EnergyModel(base_wh_per_m=0.001)

        matched = MissionSimulator2D(
            config,
            battery,
            wind,
            truth_energy,
            seed=9,
        ).run_risk_aware_recovery(self.make_selector(0.95))
        self.assertTrue(matched.success)
        self.assertFalse(matched.early_return)

        conservative_mismatch = MissionSimulator2D(
            config,
            battery,
            wind,
            truth_energy,
            seed=9,
            belief_energy=EnergyModel(base_wh_per_m=0.20),
        ).run_risk_aware_recovery(self.make_selector(0.95))
        self.assertTrue(conservative_mismatch.success)
        self.assertTrue(conservative_mismatch.early_return)
        self.assertIsNotNone(conservative_mismatch.rth_trigger_time_s)

    def test_decision_interval_must_be_positive(self):
        simulator = MissionSimulator2D(
            SimulatorConfig(),
            BatteryModel(),
            WindModel(),
            EnergyModel(),
        )
        with self.assertRaises(ValueError):
            simulator.run_risk_aware_recovery(self.make_selector(0.9), decision_interval_steps=0)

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
