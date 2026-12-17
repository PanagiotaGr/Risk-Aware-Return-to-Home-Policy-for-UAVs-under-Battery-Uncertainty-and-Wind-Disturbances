import numpy as np
import pytest

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.sequential_policy import MissionAction, SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.planning.transition_energy import transition_energy_wh
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


def test_transition_energy_accounts_for_motion_and_delay():
    position = np.array([130.0, 0.0])
    home = np.zeros(2)
    energy = EnergyModel(base_wh_per_m=0.02)
    wind = WindModel(std_mps=0)
    outbound = np.array([10.0, 0.0])
    inbound = -outbound
    outward_cost = transition_energy_wh(position, home, outbound, 3, 0, wind, energy)
    inward_cost = transition_energy_wh(position, home, inbound, 3, 0, wind, energy)
    assert outward_cost == pytest.approx(1.2 + 0.69)
    assert inward_cost == pytest.approx(1.2)
    assert transition_energy_wh(position, home, outbound, 0, 0, wind, energy) == 0


def test_transition_guard_returns_earlier_without_relaxing_reserve():
    def decision(horizon, distance):
        supervisor = RiskAwareMissionSupervisor(
            RiskAwareDestinationSelector(estimator=MonteCarloRiskEstimator(n_samples=512)),
            SequentialRiskPolicy(minimum_reserve_wh=0.5),
            continuation_buffer_wh=1.0,
            transition_horizon_s=horizon,
        )
        return supervisor.decide(
            position=np.array([distance, 0.0]),
            destinations={"home": np.zeros(2)},
            estimated_soc=0.65,
            battery=BatteryModel(capacity_wh=12, reserve_soc=0.2, soc_noise_std=0),
            wind=WindModel(std_mps=0),
            energy=EnergyModel(base_wh_per_m=0.02),
            rng=np.random.default_rng(7),
            mission_progress=0.4,
            velocity_xy_mps=np.array([10.0, 0.0]),
        )

    assert decision(0, 130).evaluation.action == MissionAction.CONTINUE_MISSION
    predicted = decision(3, 130)
    assert predicted.evaluation.action == MissionAction.RETURN_HOME_DIRECT
    assert predicted.continuation_buffer_wh == pytest.approx(2.89)
    assert predicted.evaluation.residual_energy_mean_wh >= 0.5
    assert decision(3, 230).evaluation.action == MissionAction.EMERGENCY_LAND


def test_invalid_velocity_rejected():
    with pytest.raises(ValueError):
        transition_energy_wh(
            np.zeros(2),
            np.zeros(2),
            np.array([np.nan, 0]),
            3,
            0,
            WindModel(),
            EnergyModel(),
        )
