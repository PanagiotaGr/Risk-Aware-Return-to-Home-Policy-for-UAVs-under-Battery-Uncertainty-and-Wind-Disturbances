"""Evaluate direct-return forecasts under controlled synthetic model mismatch."""

from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path

from risk_rth.evaluation.matched_return import ReturnCase, evaluate_case
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from scripts.evaluate_matched_return import DISTANCES, REGIMES, SOC_LEVELS, metrics

STRESSES = {
    "nominal": (1.0, 0.0, 1.0),
    "capacity_10": (0.9, 0.0, 1.0),
    "capacity_30": (0.7, 0.0, 1.0),
    "headwind_1": (1.0, 1.0, 1.0),
    "headwind_5": (1.0, 5.0, 1.0),
    "energy_10": (1.0, 0.0, 1.1),
    "energy_30": (1.0, 0.0, 1.3),
    "combined": (0.7, 5.0, 1.3),
}


def experiment(repeats: int, samples: int, seed: int) -> dict:
    if repeats <= 0 or samples <= 0 or seed < 0:
        raise ValueError("positive repeats/samples and nonnegative seed required")
    battery = BatteryModel(capacity_wh=30.0, soc_noise_std=0.04)
    energy = EnergyModel()
    groups: dict[str, list[dict]] = {name: [] for name in STRESSES}
    index = 0
    for regime, wind in REGIMES.items():
        for distance in DISTANCES:
            for soc in SOC_LEVELS:
                for _ in range(repeats):
                    case = ReturnCase((distance, 0.0), (0.0, 0.0), soc)
                    for name, (capacity, bias, scale) in STRESSES.items():
                        row = evaluate_case(
                            case,
                            battery,
                            wind,
                            energy,
                            seed + index,
                            samples,
                            truth_battery=replace(battery, capacity_wh=30.0 * capacity),
                            truth_wind=replace(
                                wind,
                                mean_xy_mps=(wind.mean_xy_mps[0] + bias, wind.mean_xy_mps[1]),
                            ),
                            truth_energy=replace(
                                energy, base_wh_per_m=energy.base_wh_per_m * scale
                            ),
                        )
                        groups[name].append({"regime": regime, **row})
                    index += 1
    return {
        "scope": "synthetic direct-return energy-reserve event; not flight safety",
        "seed": seed,
        "mc_samples": samples,
        "repeats_per_cell": repeats,
        "stress_parameter_order": ["capacity_scale", "headwind_bias_mps", "energy_scale"],
        "stresses": STRESSES,
        "metrics": {
            name: {key: metrics(rows, key) for key in ("legacy_p", "route_p")}
            for name, rows in groups.items()
        },
        "trials": groups,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repeats", type=int, default=20)
    parser.add_argument("--samples", type=int, default=256)
    parser.add_argument("--seed", type=int, default=41000)
    parser.add_argument("--output", type=Path, default=Path("results/mismatch/report.json"))
    args = parser.parse_args()
    report = experiment(args.repeats, args.samples, args.seed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(report["metrics"], indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
