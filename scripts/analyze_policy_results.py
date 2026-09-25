"""Analyze long-form policy trial results with paired outcome metrics.

Input CSV columns:
scenario, seed, policy, success, unsafe_failure, early_return,
mission_completed, planned_recovery, controlled_emergency,
recovery_destination, remaining_soc, distance_completed_m,
predicted_safe_probability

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
        mission_completed = [
            _as_bool(row["mission_completed"]) for row in policy_rows
        ]
        planned_recovery = [
            _as_bool(row["planned_recovery"]) for row in policy_rows
        ]
        controlled_emergency = [
            _as_bool(row["controlled_emergency"]) for row in policy_rows
        ]
        remaining_soc = [float(row["remaining_soc"]) for row in policy_rows]
        distance = [float(row["distance_completed_m"]) for row in policy_rows]
        safe_destination_ci = wilson_interval(sum(success), len(success))
        mission_completion_ci = wilson_interval(
            sum(mission_completed), len(mission_completed)
        )
        unsafe_ci = wilson_interval(sum(unsafe), len(unsafe))
        recovery_ci = wilson_interval(sum(planned_recovery), len(planned_recovery))
        emergency_ci = wilson_interval(
            sum(controlled_emergency), len(controlled_emergency)
        )

        recovery_destinations: dict[str, int] = defaultdict(int)
        for row in policy_rows:
            destination = row.get("recovery_destination", "").strip()
            if destination:
                recovery_destinations[destination] += 1

        policy_report: dict[str, object] = {
            "n_trials": len(policy_rows),
            "safe_destination_arrival_rate": sum(success) / len(success),
            "safe_destination_arrival_wilson95": list(safe_destination_ci),
            "mission_completion_rate": sum(mission_completed) / len(mission_completed),
            "mission_completion_wilson95": list(mission_completion_ci),
            "planned_recovery_rate": sum(planned_recovery) / len(planned_recovery),
            "planned_recovery_wilson95": list(recovery_ci),
            "controlled_emergency_rate": (
                sum(controlled_emergency) / len(controlled_emergency)
            ),
            "controlled_emergency_wilson95": list(emergency_ci),
            "unsafe_failure_rate": sum(unsafe) / len(unsafe),
            "unsafe_failure_wilson95": list(unsafe_ci),
            "early_return_rate": sum(early) / len(early),
            "recovery_destination_counts": dict(sorted(recovery_destinations.items())),
            "home_recovery_rate": recovery_destinations.get("home", 0) / len(policy_rows),
            "alternate_recovery_rate": (
                sum(
                    count
                    for destination, count in recovery_destinations.items()
                    if destination not in {"home", "emergency_site"}
                )
                / len(policy_rows)
            ),
            "remaining_soc": asdict(summarize(remaining_soc)),
            "distance_completed_m": asdict(summarize(distance)),
        }
        predicted = [
            float(row["predicted_safe_probability"])
            for row in policy_rows
            if row.get("predicted_safe_probability", "").strip()
        ]
        if predicted:
            policy_report["model_probability_diagnostic"] = {
                "n_predictions": len(predicted),
                "predicted_safe_probability": asdict(summarize(predicted)),
                "interpretation": (
                    "Descriptive only. Policy-trial mission success is not used "
                    "as a calibration target; canonical calibration is produced "
                    "by scripts/run_calibration_benchmark.py."
                ),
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
