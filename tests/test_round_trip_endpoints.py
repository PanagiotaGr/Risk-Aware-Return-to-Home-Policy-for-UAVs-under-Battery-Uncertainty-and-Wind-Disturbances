import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.sequential_policy import ActionEvaluation, MissionAction
from risk_rth.planning.supervisor import SupervisorDecision
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig


class ContinueThenReturn:
    def __init__(self, early=False):
        self.early = early

    def decide(self, **kwargs):
        returning = self.early and kwargs["time_s"] >= 1
        action = MissionAction.RETURN_HOME_DIRECT if returning else MissionAction.CONTINUE_MISSION
        evaluation = ActionEvaluation(action, 0, 0, 1, 1, 100, 0, 0, 0, True)
        return SupervisorDecision(
            evaluation, "home" if returning else None, np.zeros(2) if returning else None
        )


def simulator(horizon=20):
    return MissionSimulator2D(
        SimulatorConfig(
            require_round_trip=True,
            target_xy_m=(24.0, 0.0),
            max_time_s=horizon,
        ),
        BatteryModel(),
        WindModel(std_mps=0),
        EnergyModel(),
    )


def test_target_then_home_not_early_return():
    result = simulator(6).run_supervised(ContinueThenReturn())
    assert result.success and result.target_reached
    assert result.terminal_destination == "home"
    assert result.reserve_preserved
    assert not result.early_return
    assert result.rth_trigger_time_s == 3.0
    assert result.history[-1]["x_m"] == 0.0


def test_early_return_not_full_mission():
    result = simulator().run_supervised(ContinueThenReturn(early=True))
    assert result.success and result.early_return
    assert not result.target_reached
    assert result.terminal_destination == "home"


def test_outbound_target_is_not_terminal_success():
    result = simulator(3).run_supervised(ContinueThenReturn())
    assert result.target_reached
    assert not result.success
    assert result.termination_reason == "timeout"
    assert result.terminal_destination is None
