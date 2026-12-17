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
from risk_rth.evaluation.paired_events import paired_binary_events
from risk_rth.evaluation.pairing_audit import audit_pairs, truth_file_digest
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


def paired_report(
    rows: list[dict[str, str]], candidate_name: str, baseline_name: str, truth_dir: Path | None
) -> dict:
    if candidate_name == baseline_name:
        raise ValueError("candidate and baseline must be distinct")
    selected = [r for r in rows if r["policy"] in {candidate_name, baseline_name}]
    audit = audit_pairs(selected, [candidate_name, baseline_name])
    if not selected or audit["duplicates"] or audit["missing"] or audit["truth_mismatched"]:
        raise ValueError(f"incomplete, duplicate or mismatched comparison: {audit}")
    if truth_dir is not None:
        if not audit["complete_matching_hashes"]:
            raise ValueError("frozen comparison requires verified matching truth hashes")
        checked = set()
        for row in selected:
            digest = row["truth_sha256"]
            if digest not in checked:
                if truth_file_digest(truth_dir / (digest + ".json")) != digest:
                    raise ValueError("frozen truth artifact hash mismatch")
                checked.add(digest)

    candidate = {_pairing_key(r): r for r in selected if r["policy"] == candidate_name}
    baseline = {_pairing_key(r): r for r in selected if r["policy"] == baseline_name}
    if len(candidate) + len(baseline) != len(selected):
        raise ValueError("duplicate canonical scenario-seed key")
    if candidate.keys() != baseline.keys():
        raise ValueError("unmatched canonical scenario-seed key")
    common = sorted(candidate)

    def comparison(keys):
        binary = {}
        for field in ("success", "unsafe_failure", "early_return"):
            binary[field] = paired_binary_events(
                [_as_bool(candidate[key][field]) for key in keys],
                [_as_bool(baseline[key][field]) for key in keys],
            )
        paired_rows = [candidate[key] for key in keys] + [baseline[key] for key in keys]
        if all(r.get("target_reached", "").strip() for r in paired_rows):
            predicates = {
                "target_reached": lambda r: _as_bool(r["target_reached"]),
                "home_arrival": lambda r: r["terminal_destination"] == "home",
                "target_and_home": lambda r: (
                    _as_bool(r["target_reached"]) and r["terminal_destination"] == "home"
                ),
                "arrival_with_reserve": lambda r: (
                    bool(r["terminal_destination"]) and _as_bool(r["reserve_preserved"])
                ),
            }
            for field, event in predicates.items():
                binary[field] = paired_binary_events(
                    [event(candidate[key]) for key in keys],
                    [event(baseline[key]) for key in keys],
                )
        return {
            "n_pairs": len(keys),
            "binary_events": binary,
            "distance_completed_difference_m": paired_mean_difference(
                [float(candidate[key]["distance_completed_m"]) for key in keys],
                [float(baseline[key]["distance_completed_m"]) for key in keys],
            ),
            "remaining_soc_difference": paired_mean_difference(
                [float(candidate[key]["remaining_soc"]) for key in keys],
                [float(baseline[key]["remaining_soc"]) for key in keys],
            ),
        }

    groups = {
        scenario: comparison([key for key in common if key[0] == scenario])
        for scenario in sorted({key[0] for key in common})
    }
    # Keep pooled point differences only; heterogeneous strata are not iid.
    pooled = comparison(common)
    for result in pooled["binary_events"].values():
        for key in (
            "ci95_low",
            "ci95_high",
            "discordance_upper95",
            "exact_mcnemar_p",
            "interval_method",
        ):
            result.pop(key)
    for field in ("distance_completed_difference_m", "remaining_soc_difference"):
        for key in ("ci95_low", "ci95_high"):
            pooled[field].pop(key)
    return {
        "candidate": candidate_name,
        "baseline": baseline_name,
        "n_common_scenario_seed_pairs": len(common),
        "pairing_audit": audit,
        "truth_artifacts_verified": truth_dir is not None,
        "per_scenario": groups,
        "pooled_descriptive": pooled,
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, help="Long-form trial CSV")
    parser.add_argument("--output-dir", default="results/analysis")
    parser.add_argument("--candidate", default="risk_aware_mc")
    parser.add_argument("--baseline", default="fixed_battery_threshold")
    parser.add_argument("--calibration-bins", type=int, default=10)
    parser.add_argument("--truth-dir", type=Path, help="Verify frozen wind artifacts")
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
        round_trip_rows = [r for r in policy_rows if r.get("target_reached", "").strip()]
        if round_trip_rows:
            n = len(round_trip_rows)
            home = [r for r in round_trip_rows if r.get("terminal_destination") == "home"]
            arrivals = [r for r in round_trip_rows if r.get("terminal_destination")]
            policy_report["round_trip_endpoints"] = {
                "n_trials": n,
                "target_reached": sum(_as_bool(r["target_reached"]) for r in round_trip_rows),
                "home_arrival": len(home),
                "target_and_home": sum(_as_bool(r["target_reached"]) for r in home),
                "alternate_arrival": len(arrivals) - len(home),
                "arrivals_with_reserve": sum(_as_bool(r["reserve_preserved"]) for r in arrivals),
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

    if args.candidate in by_policy and args.baseline in by_policy:
        report["paired_comparison"] = paired_report(
            rows, args.candidate, args.baseline, args.truth_dir
        )
    elif args.truth_dir is not None:
        raise ValueError("requested paired policies are absent")

    with (output_dir / "evaluation_report.json").open("w", encoding="utf-8") as handle:
        json.dump(report, handle, indent=2, sort_keys=True)
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
