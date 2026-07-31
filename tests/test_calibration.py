from __future__ import annotations

import pytest

from risk_rth.evaluation.calibration import (
    brier_score,
    expected_calibration_error,
    maximum_calibration_error,
    reliability_bins,
)


def test_perfect_predictions_have_zero_brier_score() -> None:
    assert brier_score([0.0, 1.0], [False, True]) == 0.0


def test_reliability_bins_report_prediction_and_outcome_frequency() -> None:
    bins = reliability_bins([0.1, 0.2, 0.8, 0.9], [False, True, True, True], n_bins=2)
    assert len(bins) == 2
    assert bins[0].count == 2
    assert bins[0].mean_prediction == pytest.approx(0.15)
    assert bins[0].empirical_frequency == pytest.approx(0.5)
    assert bins[1].empirical_frequency == pytest.approx(1.0)


def test_calibration_errors_are_bounded() -> None:
    probabilities = [0.1, 0.2, 0.8, 0.9]
    outcomes = [False, True, True, True]
    assert 0.0 <= expected_calibration_error(probabilities, outcomes, n_bins=2) <= 1.0
    assert 0.0 <= maximum_calibration_error(probabilities, outcomes, n_bins=2) <= 1.0


def test_calibration_rejects_invalid_probabilities() -> None:
    with pytest.raises(ValueError):
        brier_score([1.2], [True])
