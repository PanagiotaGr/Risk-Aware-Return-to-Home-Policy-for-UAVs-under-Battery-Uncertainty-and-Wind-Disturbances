"""Exploratory paired score differences aggregated by test date."""

import argparse
import csv
import itertools
import json
import math
from pathlib import Path

from scripts.evaluate_empirical_energy_distribution import crps


def summarize(groups, key):
    count = len(groups)
    total = sum(g[key] for g in groups)
    n = sum(g["n"] for g in groups)
    draws = []
    for sample in itertools.product(groups, repeat=count):
        draws.append(sum(g[key] for g in sample) / sum(g["n"] for g in sample))
    draws.sort()
    extreme = 0
    for signs in itertools.product((-1, 1), repeat=count):
        signed = sum(sign * g[key] for sign, g in zip(signs, groups))
        extreme += int(abs(signed) >= abs(total) - 1e-12)
    return {
        "flight_weighted_gain": total / n,
        "day_weighted_gain": sum(g[key] / g["n"] for g in groups) / count,
        "bootstrap_low": draws[math.ceil(0.025 * len(draws)) - 1],
        "bootstrap_high": draws[math.ceil(0.975 * len(draws)) - 1],
        "sign_flip_p": extreme / 2**count,
        "bootstrap_resamples": len(draws),
        "sign_patterns": 2**count,
    }


def evaluate(rows):
    if len({r["flight"] for r in rows}) != len(rows):
        raise ValueError("Duplicate flight IDs")
    train = []
    test = []
    for row in rows:
        x = float(row["baseline_wh"])
        y = float(row["measured_wh"])
        if not math.isfinite(x) or not math.isfinite(y) or min(x, y) <= 0:
            raise ValueError("Energy must be finite and positive")
        record = (row["date"], x, y)
        if row["split"] == "train":
            train.append(record)
        elif row["split"] == "test":
            test.append(record)
        else:
            raise ValueError("Unknown split")
    if not train or not test or max(r[0] for r in train) >= min(r[0] for r in test):
        raise ValueError("Training dates must precede test dates")
    scale = sum(y for _, _, y in train) / sum(x for _, x, _ in train)
    ratios = sorted(y / (scale * x) for _, x, y in train)
    dates = sorted({r[0] for r in test})
    if len(dates) != 4:
        raise ValueError("Exact enumeration is defined for the four-date benchmark")
    groups = []
    for date in dates:
        subset = [r for r in test if r[0] == date]
        mae_gain = 0.0
        crps_gain = 0.0
        for _, baseline, y in subset:
            x = scale * baseline
            mae_gain += abs(baseline - y) - abs(x - y)
            crps_gain += abs(x - y) - crps([x * v for v in ratios], y)
        n = len(subset)
        groups.append(
            dict(
                date=date,
                n=n,
                mae_gain_sum=mae_gain,
                crps_gain_sum=crps_gain,
                mae_gain=mae_gain / n,
                crps_gain=crps_gain / n,
            )
        )
    return {
        "dataset_doi": "10.1184/R1/12683453",
        "train_n": len(train),
        "test_n": len(test),
        "test_dates": len(groups),
        "groups": groups,
        "mae": summarize(groups, "mae_gain_sum"),
        "crps": summarize(groups, "crps_gain_sum"),
        "scope": (
            "Exploratory date-cluster resampling conditional on fitted models and "
            "previously inspected test dates; not confirmatory inference."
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
