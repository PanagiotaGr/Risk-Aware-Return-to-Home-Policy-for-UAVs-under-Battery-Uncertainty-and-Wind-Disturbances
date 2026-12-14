"""Exploratory battery-health and directional wind stress of trace policies."""

import argparse
import json
import math
from pathlib import Path

from scripts import evaluate_amovfly_trace_closed_loop as pilot
from scripts import evaluate_amovfly_trace_monte_carlo as mc

STRESS_SEED = 20261211
HEALTH_RANGE = (0.85, 1.0)
WIND_RANGE = (-3.0, 3.0)
HEADWIND_GAIN = 0.08
CONDITIONS = ("baseline", "battery_only", "wind_only", "joint")


def wind_multiplier(wind_x, returning):
    """Additional hypothetical headwind penalty; no tailwind credit."""
    headwind = max(0.0, wind_x if returning else -wind_x)
    return 1.0 + HEADWIND_GAIN * headwind


def run_trial(blocks, capacity, mode, margin, health=1.0, wind_x=0.0):
    """Grid replay: controller sees nominal capacity, not latent health or wind."""
    if len(blocks) != mc.WINDOW or not all(math.isfinite(b) and b >= 0 for b in blocks):
        raise ValueError("Invalid trace window")
    if mode not in pilot.MODES or not math.isfinite(margin) or margin < 0:
        raise ValueError("Invalid policy or margin")
    if not math.isfinite(capacity) or capacity <= 0 or not 0 < health <= 1:
        raise ValueError("Invalid battery")
    if not math.isfinite(wind_x):
        raise ValueError("Invalid wind")
    predicted = blocks[0]
    if capacity < 2 * max(0.0, predicted + margin):
        raise ValueError("Initial budget too small")
    used = 0.0
    position = 0
    outbound = 0
    returning = False
    history = []
    step_distance = pilot.DT * pilot.SPEED
    target_steps = int(pilot.TARGET / step_distance)

    for step in range(mc.WINDOW):
        if returning and position == 0:
            return {"reason": "completed", "outbound_m": outbound * step_distance}
        if position == target_steps:
            returning = True
        if not returning:
            allowance = 0.0 if mode == "point" else margin
            if mode == "adaptive" and len(history) >= 5:
                allowance = max(allowance, pilot.upper(history))
            required = (position + 2) * max(0.0, predicted + allowance)
            if max(0.0, capacity - used) < required:
                returning = True
        if step + 1 >= len(blocks):
            break
        actual = blocks[step + 1] * wind_multiplier(wind_x, returning)
        used += actual
        if used >= capacity * health:
            return {"reason": "energy_depleted", "outbound_m": outbound * step_distance}
        if returning:
            position = max(0, position - 1)
        else:
            position += 1
            outbound += 1
            history.append(actual - predicted)
            history = history[-10:]
            predicted += pilot.ALPHA * (actual - predicted)

    return {"reason": "timeout", "outbound_m": outbound * step_distance}


def evaluate_records(records, draws=mc.DRAWS, seed=mc.SEED, stress_seed=STRESS_SEED):
    if not isinstance(draws, int) or draws < 2:
        raise ValueError("Need at least two draws per flight")
    rng = mc.uniforms(seed)
    stress_rng = mc.uniforms(stress_seed)
    calibration = []
    for record in records:
        if record["date"] < pilot.CUTOFF:
            calibration.extend(pilot.residuals(record["blocks"]))
    margin = pilot.upper(calibration)
    test = sorted(
        (r for r in records if r["date"] >= pilot.CUTOFF and len(r["blocks"]) >= mc.WINDOW),
        key=lambda r: r["path"],
    )
    if not test or len({r["path"] for r in test}) != len(test):
        raise ValueError("Need unique eligible test traces")
    strata = {name: [] for name in CONDITIONS}
    for record in test:
        rows = {name: [] for name in CONDITIONS}
        blocks = record["blocks"]
        eligible = len(blocks) - mc.WINDOW + 1
        for _ in range(draws):
            start = int(next(rng) * eligible)
            capacity = mc.CAPACITY[0] + (mc.CAPACITY[1] - mc.CAPACITY[0]) * next(rng)
            health = 0.85 + 0.15 * next(stress_rng)
            wind = -3.0 + 6.0 * next(stress_rng)
            window = blocks[start : start + mc.WINDOW]
            settings = ((1.0, 0.0), (health, 0.0), (1.0, wind), (health, wind))
            for name, (h, w) in zip(CONDITIONS, settings):
                row = {}
                for mode in pilot.MODES:
                    row[mode] = run_trial(window, capacity, mode, margin, h, w)
                rows[name].append(row)
        for name in CONDITIONS:
            strata[name].append(rows[name])

    results = {}
    for name in CONDITIONS:
        groups = strata[name]
        differences = mc.paired_differences(groups)
        per_flight = []
        for record, rows in zip(test, groups):
            per_flight.append({"path": record["path"], "overall": mc.summarize(rows)})
        results[name] = {
            "overall": mc.summarize([row for rows in groups for row in rows]),
            "per_flight": per_flight,
            "paired_adaptive_minus_fixed": {
                key: differences[key] for key in ("completion", "outbound_m")
            },
        }
    return {
        "seed": seed,
        "stress_seed": stress_seed,
        "draws_per_flight": draws,
        "capacity_wh": list(mc.CAPACITY),
        "health_range": list(HEALTH_RANGE),
        "wind_x_mps": list(WIND_RANGE),
        "headwind_gain": HEADWIND_GAIN,
        "calibration_n": len(calibration),
        "upper_error_wh": margin,
        "conditions": results,
    }


def evaluate(root, manifest, draws=mc.DRAWS, seed=mc.SEED, stress_seed=STRESS_SEED):
    def evaluator(records):
        return evaluate_records(records, draws, seed, stress_seed)

    return pilot.evaluate(root, manifest, evaluator=evaluator)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--draws", type=int, default=mc.DRAWS)
    parser.add_argument("--seed", type=int, default=mc.SEED)
    parser.add_argument("--stress-seed", type=int, default=STRESS_SEED)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    results = evaluate(args.dataset_root, manifest, args.draws, args.seed, args.stress_seed)
    print(json.dumps(results, indent=2))
