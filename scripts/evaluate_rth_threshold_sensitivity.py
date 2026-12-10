"""Sensitivity of an offline empirical energy decision rule to its probability threshold."""

import argparse
import csv
import json
from pathlib import Path

from scripts.evaluate_empirical_energy_distribution import evaluate as fit_distribution

BUDGETS = tuple(i / 100 for i in range(90, 111))
THRESHOLDS = (0.5, 0.7, 0.8, 0.9, 0.95, 0.97, 0.99)


def summarize(grid, n, trigger):
    result = dict(triggers=0, continue_with_shortfall=0, trigger_with_sufficient_energy=0)
    for row in grid:
        if trigger(row):
            result["triggers"] += n
            result["trigger_with_sufficient_energy"] += row["sufficient"]
        else:
            result["continue_with_shortfall"] += n - row["sufficient"]
    return result


def evaluate(rows):
    fitted = fit_distribution(rows)
    ratios = fitted["train_ratios"]
    test = [r for r in rows if r["split"] == "test"]
    n = len(test)
    observed = [(float(r["calibrated_wh"]), float(r["measured_wh"])) for r in test]
    grid = []
    for budget in BUDGETS:
        p = sum(r <= budget for r in ratios) / len(ratios)
        sufficient = sum(y <= budget * x for x, y in observed)
        grid.append(dict(budget=budget, p=p, sufficient=sufficient))
    thresholds = []
    for tau in THRESHOLDS:
        counts = summarize(grid, n, lambda r, tau=tau: r["p"] < tau)
        thresholds.append(dict(tau=tau, **counts))
    return {
        "dataset_doi": "10.1184/R1/12683453",
        "train_n": fitted["train_n"],
        "test_n": n,
        "scenario_n": len(grid) * n,
        "deterministic": summarize(grid, n, lambda r: r["budget"] < 1),
        "thresholds": thresholds,
        "scenario_grid": grid,
        "scope": (
            "Exploratory exact-CDF sensitivity on hypothetical budgets and measured flight "
            "segments; not actual RTH outcomes."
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
