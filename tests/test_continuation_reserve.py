import numpy as np
import pytest

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.sequential_policy import MissionAction, SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


def decide(distance, buffer, score_residual=True):
    supervisor = RiskAwareMissionSupervisor(
        RiskAwareDestinationSelector(estimator=MonteCarloRiskEstimator(n_samples=512)),
        SequentialRiskPolicy(minimum_reserve_wh=0.5),
        continuation_buffer_wh=buffer,
        score_return_residual=score_residual,
    )
    return supervisor.decide(
        position=np.array([distance, 0.0]),
        destinations={"home": np.zeros(2)},
        estimated_soc=0.65,
        battery=BatteryModel(capacity_wh=12.0, soc_noise_std=0.0, reserve_soc=0.2),
        wind=WindModel(std_mps=0.0),
        energy=EnergyModel(base_wh_per_m=0.02, safety_factor=1.15),
        rng=np.random.default_rng(7),
        mission_progress=0.4,
    )


def test_guard_returns_before_reserve_is_exhausted():
    assert decide(20, 1.0).evaluation.action == MissionAction.CONTINUE_MISSION
    assert decide(185, None).evaluation.action == MissionAction.CONTINUE_MISSION
    guarded = decide(185, 1.0)
    assert guarded.evaluation.action == MissionAction.RETURN_HOME_DIRECT
    assert guarded.evaluation.residual_energy_mean_wh >= 0.5


def test_guard_does_not_relax_recovery_reserve():
    assert decide(230, 1.0).evaluation.action == MissionAction.EMERGENCY_LAND


def test_invalid_buffer_is_rejected():
    with pytest.raises(ValueError):
        decide(20, float("nan"))


def test_gate_only_preserves_original_score_without_relaxing_gate():
    original = decide(20, None)
    guarded = decide(20, 1.0, False)
    assert guarded.evaluation == original.evaluation
    assert decide(185, 1.0, False).evaluation.action == MissionAction.RETURN_HOME_DIRECT
    assert decide(230, 1.0, False).evaluation.action == MissionAction.EMERGENCY_LAND
