"""Unit checks for the offline energy distribution evaluation."""

import pytest

from scripts.evaluate_empirical_energy_distribution import crps, evaluate, quantile


def test_point_mass_crps_equals_absolute_error():
    assert crps([3.0], 5.0) == pytest.approx(2.0)


def test_two_point_crps():
    assert crps([0.0, 2.0], 1.0) == pytest.approx(0.5)


def test_nearest_rank():
    assert quantile([1.0, 2.0, 3.0, 4.0], 0.75) == 3.0


def test_rejects_date_overlap():
    rows = [
        dict(flight="1", date="2019-01-01", split="train"),
        dict(flight="2", date="2019-01-01", split="test"),
    ]
    with pytest.raises(ValueError, match="Training dates"):
        evaluate(rows)
