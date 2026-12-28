from dataclasses import replace

import pytest

from risk_rth.estimation.adaptive_battery import AdaptiveBatteryObserver
from risk_rth.estimation.adaptive_energy import AdaptiveEnergyObserver
from risk_rth.estimation.adaptive_risk import AdaptiveRiskEstimator
from risk_rth.estimation.adaptive_wind import AdaptiveWindObserver
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.adaptive_supervisor import AdaptiveMissionSupervisor
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.sequential_policy import SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from risk_rth.uncertainty.step_energy import StepEnergyRiskEstimator


def test_round_trip_updates_observers_from_completed_steps():
    battery = BatteryModel()
    energy = EnergyModel()
    wind = WindModel(std_mps=0)
    estimator = StepEnergyRiskEstimator(n_samples=256)
    supervisor = RiskAwareMissionSupervisor(
        RiskAwareDestinationSelector(estimator=estimator), SequentialRiskPolicy()
    )
    adaptive = AdaptiveRiskEstimator(
        AdaptiveBatteryObserver(battery, 1.0),
        AdaptiveWindObserver(wind, beta=1.0),
        AdaptiveEnergyObserver(energy, alpha=1.0),
        estimator,
    )
    wrapper = AdaptiveMissionSupervisor(adaptive, supervisor)
    simulator = MissionSimulator2D(
        SimulatorConfig(target_xy_m=(80.0, 0.0), require_round_trip=True),
        battery,
        replace(wind, mean_xy_mps=(2.0, 0.0)),
        replace(energy, base_wh_per_m=energy.base_wh_per_m * 1.2),
    )
    result = simulator.run_supervised(supervisor, adaptive_supervisor=wrapper)
    assert result.history
    assert adaptive.wind.n_updates == len(result.history)
    assert result.history[-1]["estimated_wind_bias_x"] == pytest.approx(2.0)
    assert result.history[-1]["estimated_energy_scale"] == pytest.approx(1.2)
    assert result.termination_reason == "completed"
    assert result.target_reached
    assert result.terminal_destination == "home"
    assert result.reserve_preserved
