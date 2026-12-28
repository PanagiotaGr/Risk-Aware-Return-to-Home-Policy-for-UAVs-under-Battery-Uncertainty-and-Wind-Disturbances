import numpy as np
import pytest

from risk_rth.estimation.adaptive_wind import AdaptiveWindObserver
from risk_rth.models.wind import WindModel


def test_bias_convergence_with_nominal_gust():
    nominal = WindModel(mean_xy_mps=(1.0, 2.0), gust_amplitude_mps=2.0)
    observer = AdaptiveWindObserver(nominal)
    air = np.array([8.0, 0.0])
    bias = np.array([3.0, -2.0])
    for t in range(40):
        ground = air + nominal.deterministic(t) + bias
        observer.update(tuple(ground), tuple(air), float(t))
    np.testing.assert_allclose(observer.bias, bias, atol=0.001)
    np.testing.assert_allclose(observer.wind.mean_xy_mps, (4.0, 0.0), atol=0.001)
    assert observer.wind.std_mps == nominal.std_mps
    assert observer.wind.gust_amplitude_mps == nominal.gust_amplitude_mps
    assert observer.n_updates == 40


def test_regime_change():
    observer = AdaptiveWindObserver(WindModel(), beta=0.5)
    for t in range(20):
        observer.update((10.0, 0.0), (8.0, 0.0), float(t))
    for t in range(20, 40):
        observer.update((6.0, 1.0), (8.0, 0.0), float(t))
    np.testing.assert_allclose(observer.bias, (-2.0, 1.0), atol=0.001)


def test_reject_stale_timestamp_without_mutation():
    observer = AdaptiveWindObserver(WindModel())
    observer.update((9.0, 0.0), (8.0, 0.0), 1.0)
    previous = observer.bias.copy()
    with pytest.raises(ValueError):
        observer.update((100.0, 0.0), (8.0, 0.0), 1.0)
    np.testing.assert_array_equal(observer.bias, previous)
    assert observer.n_updates == 1


@pytest.mark.parametrize("ground", [(float("nan"), 0.0), (1.0,), (float("inf"), 0.0)])
def test_invalid_velocity(ground):
    observer = AdaptiveWindObserver(WindModel())
    with pytest.raises(ValueError):
        observer.update(ground, (8.0, 0.0), 0.0)
    assert observer.n_updates == 0


@pytest.mark.parametrize("beta", [0.0, 1.1, float("nan")])
def test_invalid_beta(beta):
    with pytest.raises(ValueError):
        AdaptiveWindObserver(WindModel(), beta=beta)
