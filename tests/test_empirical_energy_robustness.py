"""Reproduce the training-date deletion sensitivity report."""

import csv
import json
from pathlib import Path

import pytest

from scripts.evaluate_empirical_energy_robustness import evaluate


def test_reproduction():
    root = Path(__file__).resolve().parents[1] / "evidence/real_flight/cmu_12683453"
    with (root / "flight_metrics.csv").open(newline="", encoding="utf-8") as source:
        actual = evaluate(list(csv.DictReader(source)))
    expected = json.loads((root / "empirical_energy_robustness.json").read_text())
    assert actual["full"] == pytest.approx(expected["full"])
    for key in ("leave_one_training_day_out", "by_test_date"):
        assert len(actual[key]) == len(expected[key])
        for a, b in zip(actual[key], expected[key]):
            assert a["date"] == b["date"]
            assert {k: v for k, v in a.items() if k != "date"} == pytest.approx(
                {k: v for k, v in b.items() if k != "date"}
            )
    for key, values in actual["ranges"].items():
        assert values == pytest.approx(expected["ranges"][key])


def test_rejects_date_overlap():
    rows = [
        dict(flight="1", date="2019-01-01", split="train", baseline_wh=1, measured_wh=2),
        dict(flight="2", date="2019-01-02", split="train", baseline_wh=1, measured_wh=2),
        dict(flight="3", date="2019-01-02", split="test", baseline_wh=1, measured_wh=2),
    ]
    with pytest.raises(ValueError, match="strictly before"):
        evaluate(rows)
