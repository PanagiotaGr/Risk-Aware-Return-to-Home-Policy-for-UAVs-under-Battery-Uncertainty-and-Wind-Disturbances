import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.sequential_policy import SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


def test_decision_trace_contains_original_assessments_and_scored_candidates():
    supervisor = RiskAwareMissionSupervisor(
        RiskAwareDestinationSelector(estimator=MonteCarloRiskEstimator(n_samples=128)),
        SequentialRiskPolicy(),
    )
    decision = supervisor.decide(
        position=np.array([100.0, 0.0]),
        destinations={"home": np.zeros(2)},
        estimated_soc=0.8,
        battery=BatteryModel(),
        wind=WindModel(),
        energy=EnergyModel(),
        rng=np.random.default_rng(42),
        mission_progress=0.2,
    )
    assert [a.name for a in decision.assessments] == ["home"]
    assert any(c == decision.evaluation for c in decision.candidates)
    assert len(decision.candidates) == 5
