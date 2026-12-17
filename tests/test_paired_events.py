import pytest

from risk_rth.evaluation.paired_events import discordance_upper_bound, paired_binary_events


def test_zero_failures_does_not_imply_zero_uncertainty():
    result = paired_binary_events([False] * 40, [False] * 40)
    assert result["mean_difference"] == 0.0
    assert result["exact_mcnemar_p"] == 1.0
    assert result["ci95_high"] == pytest.approx(1 - 0.05 ** (1 / 40))
    assert result["ci95_low"] < 0


def test_discordant_counts_and_exact_test():
    result = paired_binary_events([True] * 5 + [False], [False] * 6)
    assert result["candidate_only"] == 5
    assert result["baseline_only"] == 0
    assert result["exact_mcnemar_p"] == pytest.approx(0.0625)
    assert result["mean_difference"] == pytest.approx(5 / 6)
    assert 5 / 6 < result["ci95_high"] < 1
    assert discordance_upper_bound(6, 6) == 1


def test_invalid_inputs():
    with pytest.raises(ValueError):
        paired_binary_events([True], [])
    with pytest.raises(ValueError):
        paired_binary_events([1], [False])
