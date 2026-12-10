"""Check date-cluster diagnostics against committed numerical evidence."""

import csv
import json
from pathlib import Path

import pytest

from scripts.evaluate_empirical_cluster_statistics import evaluate


def test_reproduction():
    root = Path(__file__).resolve().parents[1] / "evidence/real_flight/cmu_12683453"
    with (root / "flight_metrics.csv").open(newline="", encoding="utf-8") as source:
        actual = evaluate(list(csv.DictReader(source)))
    expected = json.loads((root / "empirical_cluster_statistics.json").read_text())
    assert actual["test_dates"] == expected["test_dates"] == 4
    assert actual["test_n"] == expected["test_n"] == 47
    for key in ("mae", "crps"):
        assert actual[key] == pytest.approx(expected[key])
        assert actual[key]["bootstrap_resamples"] == 256
        assert actual[key]["sign_flip_p"] == 0.125
    for a, b in zip(actual["groups"], expected["groups"]):
        assert a["date"] == b["date"]
        assert {k: v for k, v in a.items() if k != "date"} == pytest.approx(
            {k: v for k, v in b.items() if k != "date"}
        )
