import numpy as np
import pytest

from risk_rth.estimation.pose_alignment import fit_alignment, heldout_metrics


def test_known_transform_with_independent_holdout():
    rng = np.random.default_rng(42)
    points = rng.normal(size=(30, 3))
    rotation = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    translation = np.array([3, -2, 1])
    reference = points @ rotation.T + translation
    alignment = fit_alignment(points[:15], reference[:15])
    assert np.allclose(alignment.rotation, rotation)
    assert np.allclose(alignment.translation, translation)
    assert heldout_metrics(alignment, points[15:], reference[15:])["ate_rmse_m"] < 1e-10


def test_reject_collinear_and_nonfinite():
    line = np.arange(12.0).reshape(4, 3)
    with pytest.raises(ValueError):
        fit_alignment(line, line)
    line[0, 0] = np.nan
    with pytest.raises(ValueError):
        fit_alignment(line, line)


def test_does_not_hide_scale_or_reflection_error():
    points = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=float)
    scaled = fit_alignment(points, points * 2)
    reflected = fit_alignment(points, points * [-1, 1, 1])
    assert scaled.fit_rmse_m > 0.1
    assert reflected.fit_rmse_m > 0.1
    assert np.linalg.det(reflected.rotation) == pytest.approx(1.0)
