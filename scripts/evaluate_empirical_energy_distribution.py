"""Score a training-only empirical segment energy distribution offline."""

import argparse
import csv
import json
import math
from pathlib import Path


def quantile(values, p):
    if not values or not 0 < p <= 1:
        raise ValueError("Invalid quantile input")
    return values[math.ceil(p * len(values)) - 1]


def crps(values, observed):
    """Exact CRPS for an equally weighted discrete distribution."""
    ordered = sorted(values)
    n = len(ordered)
    if not n:
        raise ValueError("Empty distribution")
    absolute = sum(abs(v - observed) for v in ordered) / n
    spread = sum((2 * i - n + 1) * v for i, v in enumerate(ordered)) / n**2
    return absolute - spread


def evaluate(rows):
    train = [r for r in rows if r["split"] == "train"]
    test = [r for r in rows if r["split"] == "test"]
    if not train or not test or len(train) + len(test) != len(rows):
        raise ValueError("Invalid train/test split")
    if len({r["flight"] for r in rows}) != len(rows):
        raise ValueError("Duplicate flight IDs")
    if max(r["date"] for r in train) >= min(r["date"] for r in test):
        raise ValueError("Training dates must precede test dates")
    for row in rows:
        for key in ("measured_wh", "calibrated_wh"):
            value = float(row[key])
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Energy must be finite and positive")
    ratios = sorted(float(r["measured_wh"]) / float(r["calibrated_wh"]) for r in train)
    observed = [(float(r["calibrated_wh"]), float(r["measured_wh"])) for r in test]
    central = []
    for p in (0.5, 0.8, 0.9, 0.95):
        lo = quantile(ratios, (1 - p) / 2)
        hi = quantile(ratios, (1 + p) / 2)
        count = sum(lo * x <= y <= hi * x for x, y in observed)
        central.append(dict(nominal=p, lo=lo, hi=hi, count=count, coverage=count / len(test)))
    upper = []
    for p in (0.9, 0.95, 0.99):
        multiplier = quantile(ratios, p)
        count = sum(y <= multiplier * x for x, y in observed)
        upper.append(
            dict(nominal=p, multiplier=multiplier, count=count, coverage=count / len(test))
        )
    scores = [x * crps(ratios, y / x) for x, y in observed]
    return {
        "dataset_doi": "10.1184/R1/12683453",
        "train_n": len(train),
        "test_n": len(test),
        "train_ratios": ratios,
        "central_intervals": central,
        "upper_quantiles": upper,
        "mean_crps_wh": sum(scores) / len(test),
        "point_mae_wh": sum(abs(x - y) for x, y in observed) / len(test),
        "scope": "Offline retrospective energy distribution, not an RTH probability or flight-control model.",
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
