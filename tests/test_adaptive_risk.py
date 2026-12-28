import numpy as np
import pytest

from risk_rth.estimation.adaptive_battery import AdaptiveBatteryObserver
from risk_rth.estimation.adaptive_energy import AdaptiveEnergyObserver
from risk_rth.estimation.adaptive_risk import AdaptiveRiskEstimator
from risk_rth.estimation.adaptive_wind import AdaptiveWindObserver
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.uncertainty.step_energy import StepEnergyRiskEstimator


def make_adapter():
    return AdaptiveRiskEstimator(
        AdaptiveBatteryObserver(BatteryModel(capacity_wh=30, soc_noise_std=0), 0.8),
        AdaptiveWindObserver(WindModel(std_mps=0), beta=1.0),
        AdaptiveEnergyObserver(EnergyModel(), alpha=1.0),
        StepEnergyRiskEstimator(n_samples=32),
    )


def test_untrained_adapter_matches_nominal():
    adapter = make_adapter()
    position = np.array([100.0, 0.0])
    home = np.zeros(2)
    result = adapter.estimate(position, home, 0.2, np.random.default_rng(42))
    expected = adapter.estimator.estimate(
        position,
        home,
        0.2,
        adapter.battery.nominal,
        adapter.wind.nominal,
        adapter.energy.nominal,
        np.random.default_rng(42),
    )
    assert result.p_safe == expected.p_safe
    np.testing.assert_array_equal(
        result.required_energy_samples_wh, expected.required_energy_samples_wh
    )


def test_energy_and_wind_correction_increase_headwind_return_cost():
    adapter = make_adapter()
    position = np.array([100.0, 0.0])
    home = np.zeros(2)
    before = adapter.estimate(position, home, 0.2, np.random.default_rng(42))
    adapter.wind.update((10.0, 0.0), (8.0, 0.0), 0.0)
    adapter.energy.update(1.0, 1.3)
    after = adapter.estimate(position, home, 0.2, np.random.default_rng(42), 1.0)
    assert np.all(after.required_energy_samples_wh > before.required_energy_samples_wh)
    assert after.p_safe <= before.p_safe


def test_identified_battery_state_used_in_forecast():
    adapter = make_adapter()
    adapter.battery.update(0.7, 2.4)
    adapter.battery.update(0.6, 4.8)
    assert adapter.battery.ready
    assert adapter.battery.health == pytest.approx(0.8)
    assert adapter.battery.soc == pytest.approx(0.6)
    position = np.array([100.0, 0.0])
    home = np.zeros(2)
    result = adapter.estimate(position, home, 0.01, np.random.default_rng(42))
    expected = adapter.estimator.estimate(
        position,
        home,
        adapter.battery.soc,
        adapter.battery.battery,
        adapter.wind.wind,
        adapter.energy.energy,
        np.random.default_rng(42),
    )
    assert result.p_safe == expected.p_safe == 1.0
