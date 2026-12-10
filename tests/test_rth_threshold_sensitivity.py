"""Check sensitivity diagnostics against committed real-flight evidence."""

import csv
import json
from pathlib import Path

from scripts.evaluate_rth_threshold_sensitivity import evaluate, summarize


def test_summary_counts():
    grid = [dict(p=0.1, sufficient=1), dict(p=0.9, sufficient=2)]
    result = summarize(grid, 3, lambda r: r["p"] < 0.5)
    assert result == dict(triggers=3, continue_with_shortfall=1, trigger_with_sufficient_energy=1)


def test_reproduction_and_monotonicity():
    root = Path(__file__).resolve().parents[1] / "evidence/real_flight/cmu_12683453"
    with (root / "flight_metrics.csv").open(newline="", encoding="utf-8") as source:
        actual = evaluate(list(csv.DictReader(source)))
    expected = json.loads((root / "rth_threshold_sensitivity.json").read_text(encoding="utf-8"))
    assert actual == expected
    assert actual["scenario_n"] == 987
    counts = actual["thresholds"]
    assert all(a["triggers"] <= b["triggers"] for a, b in zip(counts, counts[1:]))
    assert all(
        a["continue_with_shortfall"] >= b["continue_with_shortfall"]
        for a, b in zip(counts, counts[1:])
    )
