import numpy as np
import pytest

from risk_rth.evaluation.slam_trajectory import trajectory_metrics


def test_identical_trajectory():
    t = np.arange(5, dtype=float)
    ref = np.column_stack((t, t, t * 0, t * 0))
    result = trajectory_metrics(ref, ref)
    assert result["ate_rmse_m"] == 0
    assert result["translation_rpe_rmse_m"] == 0
    assert result["coverage"] == 1
    assert result["rpe_pairs"] == 4


def test_constant_offset_and_linear_drift():
    t = np.arange(5, dtype=float)
    ref = np.column_stack((t, t, t * 0, t * 0))
    est = ref.copy()
    est[:, 2] += 2
    result = trajectory_metrics(ref, est)
    assert result["ate_rmse_m"] == pytest.approx(2)
    assert result["translation_rpe_rmse_m"] == 0
    est[:, 2] = t * 0.2
    result = trajectory_metrics(ref, est)
    assert result["translation_rpe_rmse_m"] == pytest.approx(0.2)


def test_interpolation_and_no_extrapolation():
    ref = [[0, 0, 0, 0], [1, 1, 0, 0], [2, 2, 0, 0]]
    est = [[-1, -1, 0, 0], [0.5, 0.5, 0, 0], [1.5, 1.5, 0, 0]]
    result = trajectory_metrics(ref, est, max_gap_s=1)
    assert result["coverage"] == pytest.approx(2 / 3)
    assert result["ate_rmse_m"] == 0
    with pytest.raises(ValueError):
        trajectory_metrics(ref, est, max_gap_s=0.1)


def test_reject_duplicate_timestamps():
    ref = [[0, 0, 0, 0], [0, 1, 0, 0]]
    with pytest.raises(ValueError):
        trajectory_metrics(ref, ref)
