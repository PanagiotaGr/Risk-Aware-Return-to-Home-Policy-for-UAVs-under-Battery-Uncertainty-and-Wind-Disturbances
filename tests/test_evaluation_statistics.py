from __future__ import annotations

import pytest

from risk_rth.evaluation.statistics import paired_mean_difference, summarize, wilson_interval


def test_summarize_reports_descriptive_statistics() -> None:
    result = summarize([1.0, 2.0, 3.0, 4.0])
    assert result.n == 4
    assert result.mean == pytest.approx(2.5)
    assert result.median == pytest.approx(2.5)
    assert result.q25 == pytest.approx(1.75)
    assert result.q75 == pytest.approx(3.25)
    assert result.minimum == 1.0
    assert result.maximum == 4.0


def test_wilson_interval_contains_observed_rate() -> None:
    low, high = wilson_interval(successes=80, trials=100)
    assert low < 0.8 < high
    assert 0.0 <= low <= high <= 1.0


def test_paired_mean_difference_uses_ordered_pairs() -> None:
    result = paired_mean_difference([0.9, 0.8, 0.7], [0.7, 0.7, 0.6])
    assert result["n_pairs"] == 3.0
    assert result["mean_difference"] == pytest.approx(0.1333333333)


def test_paired_mean_difference_rejects_unmatched_samples() -> None:
    with pytest.raises(ValueError):
        paired_mean_difference([1.0], [1.0, 2.0])
