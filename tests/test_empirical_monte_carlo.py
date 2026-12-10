"""Offline empirical Monte Carlo checks."""

import csv
import json
from pathlib import Path

import pytest

from scripts.evaluate_empirical_monte_carlo import evaluate, probabilities, sample_ratios


def test_exact_probability_and_monotonicity():
    assert probabilities([0.9, 1.0, 1.1], [0.8, 1.0, 1.1]) == pytest.approx(
        [0.0, 2 / 3, 1.0]
    )


def test_deterministic_sampling():
    ratios = [0.9, 1.0, 1.1]
    a = list(sample_ratios(ratios, 128, 1))
    assert a == list(sample_ratios(ratios, 128, 1))
    assert set(a) == set(ratios)


def test_reproduce_committed_evidence():
    root = Path(__file__).resolve().parents[1] / "evidence/real_flight/cmu_12683453"
    with (root / "flight_metrics.csv").open(newline="", encoding="utf-8") as source:
        result = evaluate(list(csv.DictReader(source)))
    expected = json.loads((root / "empirical_monte_carlo.json").read_text(encoding="utf-8"))
    assert result["train_n"] == expected["train_n"] == 148
    assert result["test_n"] == expected["test_n"] == 47
    for actual, reference in zip(result["budget_scenarios"], expected["budget_scenarios"]):
        assert actual == pytest.approx(reference)
    for actual, reference in zip(result["monte_carlo"], expected["monte_carlo"]):
        assert actual == pytest.approx(reference)
