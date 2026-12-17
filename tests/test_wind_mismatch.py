import numpy as np
import pytest

from risk_rth.models.wind import WindModel
from risk_rth.simulation.frozen_wind import FrozenWind
from scripts.run_policy_benchmark import run_config


def test_correlated_wind_stationarity_and_reproducibility():
    wind = WindModel(mean_xy_mps=(2, 0), std_mps=1.5)
    truth = FrozenWind.correlated(wind, 1, 20000, 42, 8)
    assert truth == FrozenWind.correlated(wind, 1, 20000, 42, 8)
    assert truth != FrozenWind.correlated(wind, 1, 20000, 43, 8)
    residual = np.asarray(truth.samples)[:, 0] - 2
    assert residual.mean() == pytest.approx(0, abs=0.15)
    assert residual.std() == pytest.approx(1.5, abs=0.15)
    assert np.corrcoef(residual[:-1], residual[1:])[0, 1] == pytest.approx(
        np.exp(-1 / 8), abs=0.03
    )


def test_correlated_wind_rejects_bad_grid():
    with pytest.raises(ValueError):
        FrozenWind.correlated(WindModel(), 1, 2, 7, 0)


def test_truth_override_requires_frozen_mode_and_is_shared(tmp_path):
    cfg = tmp_path / "test.yaml"
    cfg.write_text(
        "simulation: {max_time_s: 10, target_xy_m: [80, 0]}\n"
        "wind: {mean_xy_mps: [0, 0], std_mps: 0}\n"
        "wind_truth: {mean_xy_mps: [5, 0], correlation_time_s: 2}\n"
        "policy: {mc_samples: 32, tau: 0.8}\n"
    )
    policies = ["sequential_risk_supervisor", "sequential_step_energy"]
    with pytest.raises(ValueError, match="requires frozen"):
        run_config(cfg, policies, 1)
    rows = run_config(cfg, policies, 1, tmp_path / "truth")
    expected = FrozenWind.correlated(
        WindModel(mean_xy_mps=(5, 0), std_mps=0), 1.0, 10, 7, 2
    )
    assert all(row.truth_sha256 == expected.sha256 for row in rows)
    assert all(row.truth_consumed_steps > 0 for row in rows)
