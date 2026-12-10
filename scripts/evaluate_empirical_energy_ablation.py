"""Offline staged ablation of energy calibration and empirical uncertainty."""

import argparse
import csv
import json
import math
from pathlib import Path

from scripts.evaluate_empirical_energy_distribution import crps

BUDGETS = tuple(i / 100 for i in range(90, 111))
TAU = 0.95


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
    models = [
        ("uncalibrated_point", [1 / scale]),
        ("calibrated_point", [1.0]),
        ("empirical_residual", ratios),
    ]
    n = len(test) * len(BUDGETS)
    results = []
    for name, dist in models:
        crps_sum = 0.0
        brier_sum = 0.0
        triggers = 0
        shortfalls = 0
        adequate = 0
        for _, baseline, y in test:
            x = scale * baseline
            crps_sum += crps([x * v for v in dist], y)
            for budget in BUDGETS:
                p = sum(v <= budget for v in dist) / len(dist)
                label = y <= budget * x
                trigger = p < TAU
                brier_sum += (p - int(label)) ** 2
                triggers += int(trigger)
                shortfalls += int(not trigger and not label)
                adequate += int(trigger and label)
        results.append(
            dict(
                name=name,
                crps_wh=crps_sum / len(test),
                brier=brier_sum / n,
                triggers=triggers,
                continue_with_shortfall=shortfalls,
                trigger_with_sufficient_energy=adequate,
            )
        )
    return {
        "dataset_doi": "10.1184/R1/12683453",
        "train_n": len(train),
        "test_n": len(test),
        "scenario_n": n,
        "scale": scale,
        "budget_multipliers": list(BUDGETS),
        "tau": TAU,
        "models": results,
        "scope": (
            "Offline staged component comparison on common hypothetical budgets; "
            "not closed-loop ablation or RTH safety validation."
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
