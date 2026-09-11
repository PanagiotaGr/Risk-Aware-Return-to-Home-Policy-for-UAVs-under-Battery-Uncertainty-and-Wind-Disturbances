import unittest

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.sequential_policy import (
    ActionEvaluation,
    MissionAction,
    SequentialRiskPolicy,
)
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor, SupervisorDecision
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


def evaluation(action: MissionAction) -> ActionEvaluation:
    return ActionEvaluation(
        action=action,
        mission_progress=0.0,
        expected_energy_wh=0.0,
        probability_safe_completion=1.0,
        probability_safe_return=1.0,
        residual_energy_mean_wh=100.0,
        residual_energy_variance_wh2=0.0,
        wind_exposure=0.0,
        time_cost_s=0.0,
        safety_feasible=True,
        score=1.0,
    )


class ScriptedSupervisor:
    def __init__(self, decisions: list[SupervisorDecision]) -> None:
        self.decisions = decisions
        self.index = 0

    def decide(self, **_kwargs) -> SupervisorDecision:
        decision = self.decisions[min(self.index, len(self.decisions) - 1)]
        self.index += 1
        return decision


class SupervisedSimulatorTests(unittest.TestCase):
    def make_simulator(self, target=(40.0, 0.0), max_time_s=30.0):
        return MissionSimulator2D(
            SimulatorConfig(target_xy_m=target, max_time_s=max_time_s),
            BatteryModel(capacity_wh=100.0, soc_noise_std=0.0),
            WindModel(std_mps=0.0),
            EnergyModel(base_wh_per_m=0.001),
            seed=5,
        )

    def test_reduce_speed_changes_executed_velocity(self):
        supervisor = ScriptedSupervisor(
            [SupervisorDecision(evaluation(MissionAction.REDUCE_SPEED))]
        )
        result = self.make_simulator(target=(8.0, 0.0), max_time_s=5.0).run_supervised(
            supervisor, reduced_speed_fraction=0.5
        )
        self.assertTrue(result.success)
        self.assertEqual(result.history[0]["action"], MissionAction.REDUCE_SPEED.value)
        self.assertAlmostEqual(result.history[0]["speed_mps"], 4.0)
        self.assertAlmostEqual(result.history[0]["x_m"], 4.0)

    def test_hold_position_executes_zero_ground_velocity(self):
        supervisor = ScriptedSupervisor(
            [
                SupervisorDecision(evaluation(MissionAction.HOLD_POSITION)),
                SupervisorDecision(evaluation(MissionAction.CONTINUE_MISSION)),
            ]
        )
        result = self.make_simulator(target=(8.0, 0.0), max_time_s=5.0).run_supervised(
            supervisor
        )
        self.assertTrue(result.success)
        self.assertEqual(result.history[0]["action"], MissionAction.HOLD_POSITION.value)
        self.assertEqual(result.history[0]["speed_mps"], 0.0)
        self.assertEqual(result.history[0]["x_m"], 0.0)

    def test_direct_return_commits_recovery_goal(self):
        supervisor = ScriptedSupervisor(
            [
                SupervisorDecision(evaluation(MissionAction.CONTINUE_MISSION)),
                SupervisorDecision(
                    evaluation(MissionAction.RETURN_HOME_DIRECT),
                    destination_name="home",
                    destination_xy_m=np.array([0.0, 0.0]),
                ),
            ]
        )
        result = self.make_simulator(target=(80.0, 0.0), max_time_s=10.0).run_supervised(
            supervisor
        )
        self.assertTrue(result.success)
        self.assertTrue(result.early_return)
        self.assertEqual(result.rth_trigger_time_s, 1.0)
        self.assertTrue(
            any(row["action"] == MissionAction.RETURN_HOME_DIRECT.value for row in result.history)
        )

    def test_alternate_landing_changes_goal_and_remains_committed(self):
        supervisor = ScriptedSupervisor(
            [
                SupervisorDecision(evaluation(MissionAction.CONTINUE_MISSION)),
                SupervisorDecision(
                    evaluation(MissionAction.LAND_AT_ALTERNATE_SITE),
                    destination_name="alternate",
                    destination_xy_m=np.array([32.0, 0.0]),
                ),
            ]
        )
        result = self.make_simulator(target=(100.0, 0.0), max_time_s=10.0).run_supervised(
            supervisor, alternate_sites={"alternate": (32.0, 0.0)}
        )
        self.assertTrue(result.success)
        self.assertTrue(result.early_return)
        recovery_rows = [row for row in result.history if row["recovering"] == 1.0]
        self.assertTrue(recovery_rows)
        self.assertTrue(all(row["destination"] == "alternate" for row in recovery_rows))

    def test_emergency_landing_is_controlled_not_unsafe_depletion(self):
        supervisor = ScriptedSupervisor(
            [SupervisorDecision(evaluation(MissionAction.EMERGENCY_LAND))]
        )
        result = self.make_simulator().run_supervised(supervisor)
        self.assertFalse(result.success)
        self.assertFalse(result.unsafe_failure)
        self.assertTrue(result.early_return)
        self.assertEqual(result.history[-1]["action"], MissionAction.EMERGENCY_LAND.value)

    def test_real_supervisor_completes_safe_nominal_mission(self):
        supervisor = RiskAwareMissionSupervisor(
            selector=RiskAwareDestinationSelector(
                minimum_safe_probability=0.8,
                estimator=MonteCarloRiskEstimator(n_samples=64),
            ),
            policy=SequentialRiskPolicy(
                safe_return_threshold=0.8,
                minimum_reserve_wh=1.0,
            ),
        )
        result = self.make_simulator(target=(24.0, 0.0)).run_supervised(supervisor)
        self.assertTrue(result.success)
        self.assertFalse(result.unsafe_failure)
        self.assertFalse(result.early_return)
        self.assertTrue(result.history)
        self.assertTrue(
            all(row["action"] == MissionAction.CONTINUE_MISSION.value for row in result.history)
        )

    def test_supervised_parameters_are_validated(self):
        supervisor = ScriptedSupervisor(
            [SupervisorDecision(evaluation(MissionAction.CONTINUE_MISSION))]
        )
        simulator = self.make_simulator()
        with self.assertRaises(ValueError):
            simulator.run_supervised(supervisor, decision_interval_steps=0)
        with self.assertRaises(ValueError):
            simulator.run_supervised(supervisor, reduced_speed_fraction=1.0)


if __name__ == "__main__":
    unittest.main()
