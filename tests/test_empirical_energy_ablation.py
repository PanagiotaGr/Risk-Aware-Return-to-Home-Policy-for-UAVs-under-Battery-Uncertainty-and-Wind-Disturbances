"""Verify the offline ablation against committed numerical evidence."""

import csv
import json
from pathlib import Path

import pytest

from scripts.evaluate_empirical_energy_ablation import evaluate


def test_reproduction():
    root = Path(__file__).resolve().parents[1] / "evidence/real_flight/cmu_12683453"
    with (root / "flight_metrics.csv").open(newline="", encoding="utf-8") as source:
        actual = evaluate(list(csv.DictReader(source)))
    expected = json.loads((root / "empirical_energy_ablation.json").read_text())
    assert actual["scenario_n"] == expected["scenario_n"] == 987
    assert actual["scale"] == pytest.approx(expected["scale"])
    assert len(actual["models"]) == len(expected["models"]) == 3
    for a, b in zip(actual["models"], expected["models"]):
        assert a["name"] == b["name"]
        assert {k: v for k, v in a.items() if k != "name"} == pytest.approx(
            {k: v for k, v in b.items() if k != "name"}
        )
