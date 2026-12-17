import unittest
from unittest.mock import patch

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import (
    DestinationAssessment,
    RiskAwareDestinationSelector,
)
from risk_rth.planning.sequential_policy import MissionAction, SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator, RiskEstimate


class SequentialSupervisorTests(unittest.TestCase):
    def make_supervisor(self, threshold: float = 0.9) -> RiskAwareMissionSupervisor:
        selector = RiskAwareDestinationSelector(
            minimum_safe_probability=threshold,
            estimator=MonteCarloRiskEstimator(n_samples=128),
        )
        policy = SequentialRiskPolicy(
            safe_return_threshold=threshold,
            minimum_reserve_wh=0.0,
        )
        return RiskAwareMissionSupervisor(selector, policy)

    def test_nominal_state_prefers_mission_progress(self):
        decision = self.make_supervisor().decide(
            position=np.array([50.0, 0.0]),
            destinations={"home": np.array([0.0, 0.0])},
            estimated_soc=0.9,
            battery=BatteryModel(soc_noise_std=0.0),
            wind=WindModel(std_mps=0.0),
            energy=EnergyModel(base_wh_per_m=0.001),
            rng=np.random.default_rng(2),
            mission_progress=0.2,
        )
        self.assertEqual(decision.evaluation.action, MissionAction.CONTINUE_MISSION)
        self.assertIsNone(decision.destination_name)

    def test_unsafe_home_selects_safer_alternate(self):
        decision = self.make_supervisor(0.95).decide(
            position=np.array([500.0, 0.0]),
            destinations={
                "home": np.array([0.0, 0.0]),
                "alternate": np.array([490.0, 0.0]),
            },
            estimated_soc=0.18,
            battery=BatteryModel(capacity_wh=10.0, soc_noise_std=0.01),
            wind=WindModel(std_mps=0.0),
            energy=EnergyModel(),
            rng=np.random.default_rng(4),
            mission_progress=0.5,
        )
        self.assertEqual(decision.evaluation.action, MissionAction.LAND_AT_ALTERNATE_SITE)
        self.assertEqual(decision.destination_name, "alternate")
        np.testing.assert_array_equal(decision.destination_xy_m, np.array([490.0, 0.0]))

    def test_selected_alternate_matches_scored_destination(self):
        def assessment(name, p, lower, required):
            return DestinationAssessment(
                name,
                np.array([required, 0.0]),
                RiskEstimate(p, lower, 1.0, 128, np.full(128, required)),
            )

        # A more probable but much more expensive site need not maximize utility.
        assessments = [
            assessment("home", 0.0, 0.0, 100.0),
            assessment("expensive", 1.0, 0.97, 80.0),
            assessment("near", 0.98, 0.94, 1.0),
        ]
        supervisor = self.make_supervisor(0.95)
        with patch.object(supervisor.selector, "assess", return_value=assessments):
            decision = supervisor.decide(
                position=np.array([50.0, 0.0]),
                destinations={item.name: item.position_xy_m for item in assessments},
                estimated_soc=0.9,
                battery=BatteryModel(capacity_wh=100.0),
                wind=WindModel(),
                energy=EnergyModel(),
                rng=np.random.default_rng(1),
                mission_progress=0.3,
            )
        self.assertEqual(decision.evaluation.action, MissionAction.LAND_AT_ALTERNATE_SITE)
        self.assertEqual(decision.destination_name, "near")
        self.assertEqual(decision.evaluation.destination_name, "near")
        self.assertEqual(decision.evaluation.expected_energy_wh, 1.0)
        np.testing.assert_array_equal(decision.destination_xy_m, np.array([1.0, 0.0]))

    def test_shared_seed_makes_decision_reproducible(self):
        kwargs = dict(
            position=np.array([300.0, 20.0]),
            destinations={"home": np.array([0.0, 0.0])},
            estimated_soc=0.5,
            battery=BatteryModel(soc_noise_std=0.03),
            wind=WindModel(std_mps=0.8),
            energy=EnergyModel(),
            mission_progress=0.4,
        )
        first = self.make_supervisor().decide(rng=np.random.default_rng(7), **kwargs)
        second = self.make_supervisor().decide(rng=np.random.default_rng(7), **kwargs)
        self.assertEqual(first.evaluation.action, second.evaluation.action)
        self.assertEqual(first.evaluation.score, second.evaluation.score)


if __name__ == "__main__":
    unittest.main()
