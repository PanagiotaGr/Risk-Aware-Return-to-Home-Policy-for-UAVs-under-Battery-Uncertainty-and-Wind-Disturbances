import math

import numpy as np
import pytest

from risk_rth.estimation.adaptive_energy import AdaptiveEnergyObserver
from risk_rth.models.energy import EnergyModel


def test_constant_scale_convergence():
    nominal = EnergyModel()
    observer = AdaptiveEnergyObserver(nominal, alpha=0.2)
    for i in range(30):
        assert observer.update(1.0, 1.3)
        assert observer.scale == pytest.approx(1.3 - 0.3 * 0.8 ** (i + 1))
    assert observer.energy.base_wh_per_m == pytest.approx(
        nominal.base_wh_per_m * observer.scale
    )
    assert observer.nominal == nominal
    assert observer.n_updates == 30


def test_regime_change():
    observer = AdaptiveEnergyObserver(EnergyModel())
    for _ in range(40):
        observer.update(1.0, 1.5)
    assert observer.scale == pytest.approx(1.5, abs=0.001)
    for _ in range(40):
        observer.update(1.0, 0.8)
    assert observer.scale == pytest.approx(0.8, abs=0.001)


def test_seeded_measurement_noise():
    observer = AdaptiveEnergyObserver(EnergyModel(), alpha=0.1)
    rng = np.random.default_rng(42)
    for noise in rng.normal(0.0, 0.05, 200):
        observer.update(1.0, 1.3 + noise)
    assert observer.scale == pytest.approx(1.3, abs=0.05)


def test_small_interval_and_clipping():
    observer = AdaptiveEnergyObserver(EnergyModel(), alpha=1.0)
    assert not observer.update(0.001, 10.0)
    assert observer.n_updates == 0
    assert observer.scale == 1.0
    observer.update(1.0, 100.0)
    assert observer.scale == 3.0
    observer.update(1.0, 0.0)
    assert observer.scale == 0.5


@pytest.mark.parametrize(
    "predicted, measured", [(-1.0, 1.0), (1.0, -1.0), (math.nan, 1.0), (1.0, math.inf)]
)
def test_invalid_measurement(predicted, measured):
    observer = AdaptiveEnergyObserver(EnergyModel())
    with pytest.raises(ValueError):
        observer.update(predicted, measured)
    assert observer.n_updates == 0
    assert observer.scale == 1.0


@pytest.mark.parametrize("alpha", [0.0, 1.1, math.nan])
def test_invalid_alpha(alpha):
    with pytest.raises(ValueError):
        AdaptiveEnergyObserver(EnergyModel(), alpha=alpha)
