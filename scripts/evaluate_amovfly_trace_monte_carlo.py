"""Paired conditional Monte Carlo on pinned AMOVFLY traces (research only)."""

import argparse
import json
import math
import statistics
from pathlib import Path

from scripts import evaluate_amovfly_trace_closed_loop as pilot

SEED = 20261210
DRAWS = 1000
CAPACITY = (8.0, 16.0)
WINDOW = 21


def uniforms(seed):
    """Portable xorshift32 generator; integer state is identical across languages."""
    if not isinstance(seed, int) or not 0 < seed < 2**32:
        raise ValueError("Seed must be a nonzero uint32")
    state = seed
    while True:
        state ^= (state << 13) & 0xFFFFFFFF
        state ^= state >> 17
        state ^= (state << 5) & 0xFFFFFFFF
        yield state / 2**32


def summarize(rows):
    result = {}
    for mode in pilot.MODES:
        trials = [r[mode] for r in rows]
        completed = [t for t in trials if t["reason"] == "completed"]
        reached = [t for t in completed if t["outbound_m"] == pilot.TARGET]
        result[mode] = {
            "n": len(trials),
            "completed": len(completed),
            "depleted": sum(t["reason"] == "energy_depleted" for t in trials),
            "timeout": sum(t["reason"] == "timeout" for t in trials),
            "full_target": len(reached),
            "mean_outbound_m": statistics.mean(t["outbound_m"] for t in trials),
        }
    return result


def paired_differences(strata):
    """Conditional MC error of an equally weighted mean across fixed traces."""
    result = {}

    def metric(t, key):
        return int(t["reason"] == "completed") if key == "completion" else t[key]

    for key in ("completion", "outbound_m"):
        differences = []
        for rows in strata:
            delta = [metric(r["adaptive"], key) - metric(r["fixed"], key) for r in rows]
            differences.append(delta)
        mcse = math.sqrt(sum(statistics.variance(d) / len(d) for d in differences))
        mcse /= len(differences)
        result[key] = {
            "mean_difference": statistics.mean(statistics.mean(d) for d in differences),
            "conditional_mcse": mcse,
        }

    adaptive_only = 0
    fixed_only = 0
    for rows in strata:
        for row in rows:
            adaptive = row["adaptive"]["reason"] == "completed"
            fixed = row["fixed"]["reason"] == "completed"
            adaptive_only += int(adaptive and not fixed)
            fixed_only += int(fixed and not adaptive)
    result["adaptive_only_completed"] = adaptive_only
    result["fixed_only_completed"] = fixed_only
    return result


def evaluate_records(records, draws=DRAWS, seed=SEED):
    if not isinstance(draws, int) or draws < 2:
        raise ValueError("Need at least two draws per flight")
    rng = uniforms(seed)
    calibration = []
    for record in records:
        if record["date"] < pilot.CUTOFF:
            calibration.extend(pilot.residuals(record["blocks"]))
    margin = pilot.upper(calibration)
    test = []
    for record in records:
        if record["date"] >= pilot.CUTOFF and len(record["blocks"]) >= WINDOW:
            test.append(record)
    test.sort(key=lambda r: r["path"])
    if not test or len({r["path"] for r in test}) != len(test):
        raise ValueError("Need unique eligible test traces")
    strata = []
    per_flight = []
    for record in test:
        blocks = record["blocks"]
        eligible = len(blocks) - WINDOW + 1
        rows = []
        for _ in range(draws):
            start = int(next(rng) * eligible)
            capacity = CAPACITY[0] + (CAPACITY[1] - CAPACITY[0]) * next(rng)
            window = blocks[start : start + WINDOW]
            # Each mode gets identical initial state and measured sequence.
            row = {mode: pilot.run_trial(window, capacity, mode, margin) for mode in pilot.MODES}
            rows.append(row)
        strata.append(rows)
        summary = {"path": record["path"], "eligible_starts": eligible, "overall": summarize(rows)}
        per_flight.append(summary)
    return {
        "seed": seed,
        "draws_per_flight": draws,
        "capacity_wh": list(CAPACITY),
        "calibration_n": len(calibration),
        "upper_error_wh": margin,
        "overall": summarize([r for rows in strata for r in rows]),
        "per_flight": per_flight,
        "paired_adaptive_minus_fixed": paired_differences(strata),
        "scope": (
            "Exploratory conditional Monte Carlo on four previously inspected measured "
            "traces; synthetic capacity and start, direction-independent energy replay, "
            "not independent flight validation."
        ),
    }


def evaluate(root, manifest, draws=DRAWS, seed=SEED):
    def evaluator(records):
        return evaluate_records(records, draws, seed)

    return pilot.evaluate(root, manifest, evaluator=evaluator)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--draws", type=int, default=DRAWS)
    parser.add_argument("--seed", type=int, default=SEED)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    print(json.dumps(evaluate(args.dataset_root, manifest, args.draws, args.seed), indent=2))
