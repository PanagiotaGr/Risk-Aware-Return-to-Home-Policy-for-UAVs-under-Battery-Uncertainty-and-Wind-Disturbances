"""Evaluate empirical energy-error intervals on held-out flight dates."""

import argparse
import csv
import json
import math
from pathlib import Path


def summarize(rows, lower, upper):
    n = len(rows)
    above = sum(float(r["measured_wh"]) > upper * float(r["calibrated_wh"]) for r in rows)
    below = sum(float(r["measured_wh"]) < lower * float(r["calibrated_wh"]) for r in rows)
    return {
        "n": n,
        "covered": n - above - below,
        "above": above,
        "below": below,
        "coverage": (n - above - below) / n,
    }


def evaluate(rows):
    train = [r for r in rows if r["split"] == "train"]
    test = [r for r in rows if r["split"] == "test"]
    if not train or not test or len(train) + len(test) != len(rows):
        raise ValueError("Both splits must be populated; unknown split rejected")
    if len({r["flight"] for r in rows}) != len(rows):
        raise ValueError("Duplicate flight IDs")
    train_dates = {r["date"] for r in train}
    test_dates = {r["date"] for r in test}
    if max(train_dates) >= min(test_dates):
        raise ValueError("Training dates must precede all test dates")
    for r in rows:
        for key in ("measured_wh", "calibrated_wh"):
            value = float(r[key])
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Energy must be finite and positive")
    ratios = sorted(float(r["measured_wh"]) / float(r["calibrated_wh"]) for r in train)
    lower = ratios[math.ceil(0.05 * len(ratios)) - 1]
    upper = ratios[math.ceil(0.95 * len(ratios)) - 1]
    return {
        "method": (
            "nearest-rank empirical 5th/95th percentiles of measured/calibrated segment "
            "energy; fitted on training dates only"
        ),
        "nominal_coverage": 0.9,
        "lower_ratio": lower,
        "upper_ratio": upper,
        "train": summarize(train, lower, upper),
        "test": summarize(test, lower, upper),
        "by_test_date": [
            {
                "date": date,
                **summarize([r for r in test if r["date"] == date], lower, upper),
            }
            for date in sorted(test_dates)
        ],
        "scope": (
            "Retrospective segment-energy uncertainty; not wind-vector, battery SoC, "
            "or RTH safety calibration."
        ),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with args.csv_path.open(newline="", encoding="utf-8") as source:
        report = evaluate(list(csv.DictReader(source)))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
