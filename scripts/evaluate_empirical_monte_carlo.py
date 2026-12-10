"""Offline Monte Carlo benchmark for an empirical segment-energy distribution."""

import argparse
import csv
import json
import math
from pathlib import Path

BUDGETS = (0.9, 0.95, 1.0, 1.05, 1.1)
SAMPLE_SIZES = (128, 512, 2048, 8192)


def sample_ratios(ratios, n, seed):
    """Deterministic 32-bit LCG for cross-language reproduction, not operational use."""
    if not ratios or n <= 0 or not 0 <= seed < 2**32:
        raise ValueError("Invalid sampling input")
    state = seed
    for _ in range(n):
        state = (1664525 * state + 1013904223) % 2**32
        yield ratios[state * len(ratios) // 2**32]


def probabilities(ratios, budgets):
    if not ratios:
        raise ValueError("Empty distribution")
    return [sum(r <= b for r in ratios) / len(ratios) for b in budgets]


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
    exact = probabilities(ratios, BUDGETS)
    scenarios = []
    for budget, p in zip(BUDGETS, exact):
        labels = [
            int(float(r["measured_wh"]) <= budget * float(r["calibrated_wh"]))
            for r in test
        ]
        scenarios.append(
            dict(
                budget_multiplier=budget,
                exact_probability=p,
                observed_count=sum(labels),
                n=len(labels),
                observed_frequency=sum(labels) / len(labels),
                brier=sum((p - y) ** 2 for y in labels) / len(labels),
            )
        )
    convergence = []
    for n in SAMPLE_SIZES:
        errors = []
        for seed in range(1, 33):
            draws = list(sample_ratios(ratios, n, seed))
            estimates = probabilities(draws, BUDGETS)
            errors.extend(a - b for a, b in zip(estimates, exact))
        convergence.append(
            dict(
                n=n,
                seed_count=32,
                rmse=math.sqrt(sum(e**2 for e in errors) / len(errors)),
                max_absolute_error=max(abs(e) for e in errors),
                expected_rmse=math.sqrt(
                    sum(p * (1 - p) / n for p in exact) / len(exact)
                ),
            )
        )
    return {
        "dataset_doi": "10.1184/R1/12683453",
        "train_n": len(train),
        "test_n": len(test),
        "budget_scenarios": scenarios,
        "monte_carlo": convergence,
        "scope": (
            "Hypothetical energy thresholds on retrospective measured segments; "
            "not real RTH outcomes or remaining-energy estimates."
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
