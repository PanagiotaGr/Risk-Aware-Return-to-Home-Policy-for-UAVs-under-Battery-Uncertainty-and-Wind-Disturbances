"""Reproduce a preregistered synthetic direct-return calibration stress experiment."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from pathlib import Path

from risk_rth.evaluation.calibration import (
    brier_score,
    expected_calibration_error,
    reliability_bins,
)
from risk_rth.evaluation.matched_return import ReturnCase, evaluate_case
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel

REGIMES = {
    "calm": WindModel(std_mps=0.5),
    "headwind": WindModel(mean_xy_mps=(4.0, 0.0), std_mps=1.5),
    "gust": WindModel(mean_xy_mps=(2.0, 1.0), std_mps=1.5, gust_amplitude_mps=3.0),
}
DISTANCES = (100.0, 250.0, 400.0)
SOC_LEVELS = (0.12, 0.2, 0.3, 0.45)


def metrics(rows: list[dict], key: str) -> dict:
    probabilities = [row[key] for row in rows]
    outcomes = [row["reserve_event"] for row in rows]
    return {
        "n": len(rows),
        "event_frequency": sum(outcomes) / len(rows),
        "brier": brier_score(probabilities, outcomes),
        "ece": expected_calibration_error(probabilities, outcomes),
        "bins": [asdict(b) for b in reliability_bins(probabilities, outcomes)],
    }


def experiment(repeats: int, samples: int, seed: int) -> dict:
    if repeats <= 0 or samples <= 0 or seed < 0:
        raise ValueError("positive repeats/samples and nonnegative seed required")
    battery = BatteryModel(capacity_wh=30.0, soc_noise_std=0.04)
    energy = EnergyModel()
    rows = []
    for regime, wind in REGIMES.items():
        for distance in DISTANCES:
            for soc in SOC_LEVELS:
                for _ in range(repeats):
                    case = ReturnCase((distance, 0.0), (0.0, 0.0), soc)
                    row = evaluate_case(case, battery, wind, energy, seed + len(rows), samples)
                    rows.append({"regime": regime, **row})
    groups = {"overall": rows}
    groups.update({name: [r for r in rows if r["regime"] == name] for name in REGIMES})
    return {
        "scope": "synthetic 2D direct-return energy-reserve event; not flight safety",
        "event": "required energy to exact destination <= sampled usable energy above reserve",
        "seed": seed,
        "mc_samples": samples,
        "repeats_per_cell": repeats,
        "battery": asdict(battery),
        "energy": asdict(energy),
        "regimes": {name: asdict(wind) for name, wind in REGIMES.items()},
        "distance_grid_m": DISTANCES,
        "soc_grid": SOC_LEVELS,
        "metrics": {
            name: {key: metrics(group, key) for key in ("legacy_p", "route_p")}
            for name, group in groups.items()
        },
        "trials": rows,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repeats", type=int, default=20)
    parser.add_argument("--samples", type=int, default=256)
    parser.add_argument("--seed", type=int, default=41000)
    parser.add_argument("--output", type=Path, default=Path("results/matched_return/report.json"))
    args = parser.parse_args()
    report = experiment(args.repeats, args.samples, args.seed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(report["metrics"]["overall"], indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
