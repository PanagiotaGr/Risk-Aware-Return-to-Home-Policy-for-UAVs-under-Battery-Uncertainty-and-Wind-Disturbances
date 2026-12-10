"""Sensitivity of empirical energy calibration to deletion of training dates."""

import argparse
import csv
import json
import math
from pathlib import Path


def metrics(train, test):
    scale = sum(y for _, _, y in train) / sum(x for _, x, _ in train)
    ratios = sorted(y / (scale * x) for _, x, y in train)
    lo = ratios[math.ceil(0.05 * len(ratios)) - 1]
    hi = ratios[math.ceil(0.95 * len(ratios)) - 1]
    errors = [scale * x - y for _, x, y in test]
    covered = sum(lo * scale * x <= y <= hi * scale * x for _, x, y in test)
    return {
        "train_n": len(train),
        "test_n": len(test),
        "scale": scale,
        "mae": sum(abs(e) for e in errors) / len(errors),
        "rmse": math.sqrt(sum(e * e for e in errors) / len(errors)),
        "coverage": covered / len(test),
        "covered": covered,
    }


def evaluate(rows):
    train = []
    test = []
    if len({r["flight"] for r in rows}) != len(rows):
        raise ValueError("Duplicate flight IDs")
    for row in rows:
        x = float(row["baseline_wh"])
        y = float(row["measured_wh"])
        if not math.isfinite(x) or not math.isfinite(y) or min(x, y) <= 0:
            raise ValueError("Energy must be finite and positive")
        if row["split"] == "train":
            train.append((row["date"], x, y))
        elif row["split"] == "test":
            test.append((row["date"], x, y))
        else:
            raise ValueError("Unknown split")
    dates = sorted({d for d, _, _ in train})
    if len(dates) < 2 or not test or dates[-1] >= min(d for d, _, _ in test):
        raise ValueError("Require multiple training dates strictly before test dates")
    loo = []
    for date in dates:
        subset = [r for r in train if r[0] != date]
        loo.append(dict(date=date, **metrics(subset, test)))
    by_date = []
    for date in sorted({d for d, _, _ in test}):
        subset = [r for r in test if r[0] == date]
        by_date.append(dict(date=date, **metrics(train, subset)))
    ranges = {}
    for key in ("scale", "mae", "rmse", "coverage"):
        values = [r[key] for r in loo]
        ranges[key] = [min(values), max(values)]
    return {
        "dataset_doi": "10.1184/R1/12683453",
        "full": metrics(train, test),
        "leave_one_training_day_out": loo,
        "by_test_date": by_date,
        "ranges": ranges,
        "scope": (
            "Exploratory training-date deletion sensitivity on previously inspected test "
            "dates; not independent validation or RTH safety evidence."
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
