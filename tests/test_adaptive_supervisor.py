import numpy as np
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
from risk_rth.uncertainty.step_energy import StepEnergyRiskEstimator


def test_adaptive_supervisor_corrects_route_assessments():
    estimator = StepEnergyRiskEstimator(n_samples=64)
    adaptive = AdaptiveRiskEstimator(
        AdaptiveBatteryObserver(BatteryModel(), 0.8),
        AdaptiveWindObserver(WindModel(std_mps=0), beta=1.0),
        AdaptiveEnergyObserver(EnergyModel(), alpha=1.0),
        estimator,
    )
    supervisor = RiskAwareMissionSupervisor(
        RiskAwareDestinationSelector(estimator=estimator), SequentialRiskPolicy()
    )
    wrapper = AdaptiveMissionSupervisor(adaptive, supervisor)
    position = np.array([100.0, 0.0])
    destinations = {"home": np.zeros(2), "alternate": np.array([80.0, 0.0])}
    before = wrapper.decide(position, destinations, 0.8, np.random.default_rng(42), 0.5)
    adaptive.energy.update(1.0, 1.3)
    after = wrapper.decide(position, destinations, 0.8, np.random.default_rng(42), 0.5)
    for old, new in zip(before.assessments, after.assessments):
        assert old.name == new.name
        assert new.mean_required_energy_wh == pytest.approx(1.3 * old.mean_required_energy_wh)
    with pytest.raises(ValueError):
        AdaptiveMissionSupervisor(
            adaptive,
            RiskAwareMissionSupervisor(RiskAwareDestinationSelector(), SequentialRiskPolicy()),
        )
