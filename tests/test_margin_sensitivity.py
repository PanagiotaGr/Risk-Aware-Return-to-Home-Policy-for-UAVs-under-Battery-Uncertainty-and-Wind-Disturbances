import pytest

from scripts.evaluate_margin_sensitivity import MULTIPLIERS, sweep


def test_sweep_paired_counts():
    results = sweep([[0.0] * 120], [0.0], 1.0)
    assert len(results) == len(MULTIPLIERS)
    for result in results:
        assert result["n"] == 6
        assert sum(
            result[k]
            for k in ("returned_with_reserve", "reserve_violation", "depleted", "timeout")
        ) == 6
    assert results[-1]["mean_outbound_m"] <= results[0]["mean_outbound_m"]


def test_empty_sweep():
    with pytest.raises(ValueError):
        sweep([], [0.0], 1.0)
