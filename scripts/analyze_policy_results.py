"""Analyze long-form policy trial results with paired and calibration metrics.

Input CSV columns:
scenario, seed, policy, success, unsafe_failure, early_return,
remaining_soc, distance_completed_m, predicted_safe_probability

The prediction column may be empty for non-probabilistic baselines. The script
never fabricates missing outcomes or probabilities.
"""

from __future__ import annotations

import argparse
import csv
import json
from collections import defaultdict
from dataclasses import asdict
from pathlib import Path

from risk_rth.evaluation.calibration import (
    brier_score,
    expected_calibration_error,
    maximum_calibration_error,
    reliability_bins,
)
from risk_rth.evaluation.statistics import paired_mean_difference, summarize, wilson_interval


def _as_bool(value: str) -> bool:
    normalized = value.strip().lower()
    if normalized in {"1", "true", "yes"}:
        return True
    if normalized in {"0", "false", "no"}:
        return False
    raise ValueError(f"Invalid boolean value: {value!r}")


def _pairing_key(row: dict[str, str]) -> tuple[str, int]:
    """Return the scenario-seed key used for paired policy comparisons."""

    return row["scenario"], int(row["seed"])


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, help="Long-form trial CSV")
    parser.add_argument("--output-dir", default="results/analysis")
    parser.add_argument("--candidate", default="risk_aware_mc")
    parser.add_argument("--baseline", default="fixed_battery_threshold")
    parser.add_argument("--calibration-bins", type=int, default=10)
    args = parser.parse_args()

    rows: list[dict[str, str]] = []
    with Path(args.input).open(encoding="utf-8", newline="") as handle:
        rows.extend(csv.DictReader(handle))
    if not rows:
        raise ValueError("Input CSV contains no trial rows")

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    by_policy: dict[str, list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        by_policy[row["policy"]].append(row)

    report: dict[str, object] = {"policies": {}, "paired_comparison": {}}
    for policy, policy_rows in sorted(by_policy.items()):
        success = [_as_bool(row["success"]) for row in policy_rows]
        unsafe = [_as_bool(row["unsafe_failure"]) for row in policy_rows]
        early = [_as_bool(row["early_return"]) for row in policy_rows]
        remaining_soc = [float(row["remaining_soc"]) for row in policy_rows]
        distance = [float(row["distance_completed_m"]) for row in policy_rows]
        success_ci = wilson_interval(sum(success), len(success))
        unsafe_ci = wilson_interval(sum(unsafe), len(unsafe))
        termination_counts: dict[str, int] = {}
        for row in policy_rows:
            reason = row.get("termination_reason", "").strip() or "unrecorded"
            termination_counts[reason] = termination_counts.get(reason, 0) + 1
        policy_report: dict[str, object] = {
            "n_trials": len(policy_rows),
            "termination_reasons": termination_counts,
            "mission_success_rate": sum(success) / len(success),
            "mission_success_wilson95": list(success_ci),
            "unsafe_failure_rate": sum(unsafe) / len(unsafe),
            "unsafe_failure_wilson95": list(unsafe_ci),
            "early_return_rate": sum(early) / len(early),
            "remaining_soc": asdict(summarize(remaining_soc)),
            "distance_completed_m": asdict(summarize(distance)),
        }
        predicted = [
            (float(row["predicted_safe_probability"]), _as_bool(row["success"]))
            for row in policy_rows
            if row.get("predicted_safe_probability", "").strip()
        ]
        if predicted:
            probabilities = [item[0] for item in predicted]
            outcomes = [item[1] for item in predicted]
            policy_report["exploratory_probability_outcome_association"] = {
                "warning": (
                    "Forecast safe-return events are not paired to matching "
                    "realized counterfactual safe-return outcomes. These "
                    "scores use terminal success and must NOT be interpreted "
                    "as safe-return probability calibration."
                ),
                "n_predictions": len(predicted),
                "brier_score": brier_score(probabilities, outcomes),
                "expected_calibration_error": expected_calibration_error(
                    probabilities, outcomes, n_bins=args.calibration_bins
                ),
                "maximum_calibration_error": maximum_calibration_error(
                    probabilities, outcomes, n_bins=args.calibration_bins
                ),
                "bins": [
                    asdict(item)
                    for item in reliability_bins(
                        probabilities, outcomes, n_bins=args.calibration_bins
                    )
                ],
            }
        report["policies"][policy] = policy_report

    candidate = {_pairing_key(row): row for row in by_policy.get(args.candidate, [])}
    baseline = {_pairing_key(row): row for row in by_policy.get(args.baseline, [])}
    common = sorted(candidate.keys() & baseline.keys())
    if common:
        report["paired_comparison"] = {
            "candidate": args.candidate,
            "baseline": args.baseline,
            "n_common_scenario_seed_pairs": len(common),
            "unsafe_failure_difference": paired_mean_difference(
                [float(_as_bool(candidate[item]["unsafe_failure"])) for item in common],
                [float(_as_bool(baseline[item]["unsafe_failure"])) for item in common],
            ),
            "distance_completed_difference_m": paired_mean_difference(
                [float(candidate[item]["distance_completed_m"]) for item in common],
                [float(baseline[item]["distance_completed_m"]) for item in common],
            ),
            "remaining_soc_difference": paired_mean_difference(
                [float(candidate[item]["remaining_soc"]) for item in common],
                [float(baseline[item]["remaining_soc"]) for item in common],
            ),
        }

    with (output_dir / "evaluation_report.json").open("w", encoding="utf-8") as handle:
        json.dump(report, handle, indent=2, sort_keys=True)
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
