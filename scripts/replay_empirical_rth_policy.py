"""Offline segment-budget decision replay; never used by live flight controllers."""

import argparse
import csv
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from risk_rth.planning.policies import RiskAwareMonteCarloPolicy
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator
from scripts.evaluate_empirical_energy_distribution import evaluate as fit_distribution

BUDGETS = (0.9, 0.95, 1.0, 1.05, 1.1)
N_SAMPLES = 8192
SEED = 1
TAU = 0.95


@dataclass(frozen=True, kw_only=True)
class SegmentReplayEstimator(MonteCarloRiskEstimator):
    """Adapt precomputed synthetic energy ratios to the existing policy interface.

    All quantities are normalized by the calibrated segment energy. This is
    an offline adapter, not a spatial return-energy model or battery estimator.
    """

    ratio_draws: np.ndarray
    budget_multiplier: float

    def estimate(self, *args, **kwargs):
        available = np.full(self.n_samples, self.budget_multiplier)
        return self._risk_estimate(self.ratio_draws, available)


def summarize(triggers, sufficient):
    return {
        "triggers": sum(triggers),
        "continue_with_shortfall": sum(not t and not y for t, y in zip(triggers, sufficient)),
        "trigger_with_sufficient_energy": sum(t and y for t, y in zip(triggers, sufficient)),
    }


def evaluate(rows):
    fitted = fit_distribution(rows)
    ratios = fitted["train_ratios"]
    test = [r for r in rows if r["split"] == "test"]
    state = SEED
    draws = []
    for _ in range(N_SAMPLES):
        state = (1664525 * state + 1013904223) % 2**32
        draws.append(ratios[state * len(ratios) // 2**32])
    draws = np.asarray(draws, dtype=float)
    results = []
    for budget in BUDGETS:
        # The adapter ignores the spatial, wind and battery arguments by design.
        estimator = SegmentReplayEstimator(
            n_samples=N_SAMPLES, ratio_draws=draws, budget_multiplier=budget
        )
        policy = RiskAwareMonteCarloPolicy(tau=TAU, estimator=estimator)
        trigger, estimate = policy.should_return(None, None, 0.0, None, None, None, None, 0.0)
        sufficient = [
            float(r["measured_wh"]) <= budget * float(r["calibrated_wh"]) for r in test
        ]
        # Equivalent to the existing deterministic policy at this normalized budget.
        deterministic = summarize([budget < 1.0] * len(test), sufficient)
        risk_aware = summarize([trigger] * len(test), sufficient)
        results.append(
            dict(
                budget_multiplier=budget,
                mc_probability=estimate.p_safe,
                n=len(test),
                sufficient=sum(sufficient),
                deterministic=deterministic,
                risk_aware=risk_aware,
            )
        )
    totals = {
        name: {key: sum(r[name][key] for r in results) for key in results[0][name]}
        for name in ("deterministic", "risk_aware")
    }
    return {
        "dataset_doi": "10.1184/R1/12683453",
        "train_n": fitted["train_n"],
        "test_n": len(test),
        "scenario_n": len(test) * len(BUDGETS),
        "n_samples": N_SAMPLES,
        "seed": SEED,
        "tau": TAU,
        "per_budget": results,
        "totals": totals,
        "scope": (
            "Offline decision-rule replay of measured segment consumption with hypothetical "
            "budgets; not actual RTH decisions, trajectories, or safety."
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
