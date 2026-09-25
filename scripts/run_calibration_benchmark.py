"""Generate forecast-outcome pairs for safe-arrival calibration.

Each sampled decision state is evaluated for every configured recovery
destination. The controller predicts safe-arrival probability with its belief
models; an independent truth rollout then realizes the same direct-recovery
event. This produces a calibration dataset that is separate from policy
selection effects.
"""

from __future__ import annotations

import argparse
import csv
import json
from collections import defaultdict
from dataclasses import asdict
from pathlib import Path

import numpy as np

from risk_rth.evaluation.calibration import (
    brier_score,
    expected_calibration_error,
    maximum_calibration_error,
    reliability_bins,
)
from risk_rth.evaluation.recovery_calibration import simulate_direct_recovery
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator
from risk_rth.utils.config import load_yaml


def _seeded_rng(*parts: int) -> np.random.Generator:
    return np.random.default_rng(np.random.SeedSequence(parts))


def _scenario_records(
    config_path: Path,
    *,
    states_override: int | None,
) -> list[dict[str, object]]:
    cfg = load_yaml(config_path)
    scenario = str(cfg.get("name", config_path.stem))
    seed = int(cfg.get("seed", 7))

    simulation_cfg = cfg.get("simulation", {})
    truth_battery_cfg = cfg.get("battery", {})
    truth_wind_cfg = cfg.get("wind", {})
    truth_energy_cfg = cfg.get("energy", {})

    belief_battery_cfg = {
        **truth_battery_cfg,
        **cfg.get("belief_battery", {}),
    }
    belief_wind_cfg = {
        **truth_wind_cfg,
        **cfg.get("belief_wind", {}),
    }
    belief_energy_cfg = {
        **truth_energy_cfg,
        **cfg.get("belief_energy", {}),
    }

    truth_battery = BatteryModel(**truth_battery_cfg)
    truth_wind = WindModel(**truth_wind_cfg)
    truth_energy = EnergyModel(**truth_energy_cfg)
    belief_battery = BatteryModel(**belief_battery_cfg)
    belief_wind = WindModel(**belief_wind_cfg)
    belief_energy = EnergyModel(**belief_energy_cfg)

    policy_cfg = cfg.get("policy", {})
    estimator = MonteCarloRiskEstimator(
        n_samples=int(policy_cfg.get("mc_samples", 512))
    )

    calibration_cfg = cfg.get("calibration", {})
    n_states = int(
        states_override
        if states_override is not None
        else calibration_cfg.get("states", 250)
    )
    if n_states <= 0:
        raise ValueError("calibration state count must be positive")

    min_fraction = float(calibration_cfg.get("min_route_fraction", 0.05))
    max_fraction = float(calibration_cfg.get("max_route_fraction", 0.95))
    min_soc = float(calibration_cfg.get("min_soc", 0.12))
    max_soc = float(calibration_cfg.get("max_soc", 0.90))
    lateral_std_m = float(calibration_cfg.get("lateral_std_m", 40.0))
    boundary_fraction = float(calibration_cfg.get("boundary_fraction", 0.8))
    boundary_soc_std = float(calibration_cfg.get("boundary_soc_std", 0.03))

    if not 0.0 <= min_fraction < max_fraction <= 1.0:
        raise ValueError("route fractions must satisfy 0 <= min < max <= 1")
    if not 0.0 <= min_soc < max_soc <= 1.0:
        raise ValueError("SoC range must satisfy 0 <= min < max <= 1")
    if lateral_std_m < 0.0:
        raise ValueError("lateral_std_m must be non-negative")
    if not 0.0 <= boundary_fraction <= 1.0:
        raise ValueError("boundary_fraction must lie in [0, 1]")
    if boundary_soc_std < 0.0:
        raise ValueError("boundary_soc_std must be non-negative")

    home = np.asarray(
        simulation_cfg.get("home_xy_m", [0.0, 0.0]),
        dtype=float,
    )
    target = np.asarray(
        simulation_cfg.get("target_xy_m", [600.0, 0.0]),
        dtype=float,
    )
    route = target - home
    route_length = float(np.linalg.norm(route))
    if route_length <= 0.0:
        raise ValueError("home and target must be distinct")
    normal = np.array([-route[1], route[0]], dtype=float) / route_length

    destinations: dict[str, np.ndarray] = {"home": home}
    for name, xy in cfg.get("alternate_sites", {}).items():
        destinations[str(name)] = np.asarray(xy, dtype=float)

    dt_s = float(simulation_cfg.get("dt_s", 1.0))
    speed_mps = float(simulation_cfg.get("cruise_speed_mps", 8.0))
    landing_radius_m = float(simulation_cfg.get("landing_radius_m", 5.0))
    max_time_s = float(simulation_cfg.get("max_time_s", 300.0))

    records: list[dict[str, object]] = []
    state_rng = _seeded_rng(seed, 101)

    for state_id in range(n_states):
        fraction = float(state_rng.uniform(min_fraction, max_fraction))
        lateral_offset = float(state_rng.normal(0.0, lateral_std_m))
        position = home + fraction * route + lateral_offset * normal
        start_time_s = float(state_rng.uniform(0.0, max_time_s))

        # Calibration needs both representative operating states and enough
        # samples near the decision boundary to populate intermediate
        # probability bins. Boundary-focused states are generated from the
        # controller belief only; truth outcomes are never used to choose them.
        if state_rng.random() < boundary_fraction:
            destination_items = list(destinations.items())
            anchor_index = int(state_rng.integers(0, len(destination_items)))
            anchor_name, anchor_destination = destination_items[anchor_index]
            anchor_required_wh = belief_energy.required_energy_wh(
                position,
                anchor_destination,
                belief_wind.deterministic(start_time_s),
            )
            effective_belief_capacity_wh = (
                belief_battery.capacity_wh * max(belief_battery.health, 1e-9)
            )
            critical_soc = (
                belief_battery.reserve_soc
                + anchor_required_wh / effective_belief_capacity_wh
            )
            true_soc = float(
                np.clip(
                    state_rng.normal(critical_soc, boundary_soc_std),
                    min_soc,
                    max_soc,
                )
            )
            sampling_mode = "boundary"
            anchor_destination_name = anchor_name
        else:
            true_soc = float(state_rng.uniform(min_soc, max_soc))
            sampling_mode = "broad"
            anchor_destination_name = ""

        estimated_soc = float(
            np.clip(
                true_soc
                + state_rng.normal(
                    0.0,
                    truth_battery.soc_noise_std,
                ),
                0.0,
                1.0,
            )
        )

        prediction_rng = _seeded_rng(seed, state_id, 202)
        estimates = estimator.estimate_destinations(
            position=position,
            destinations=destinations,
            estimated_soc=estimated_soc,
            battery=belief_battery,
            wind=belief_wind,
            energy=belief_energy,
            rng=prediction_rng,
            time_s=start_time_s,
        )

        for destination_index, (destination_name, destination) in enumerate(
            destinations.items()
        ):
            outcome = simulate_direct_recovery(
                position_xy_m=position,
                destination_xy_m=destination,
                initial_soc=true_soc,
                battery=truth_battery,
                wind=truth_wind,
                energy=truth_energy,
                rng=_seeded_rng(
                    seed,
                    state_id,
                    303,
                    destination_index,
                ),
                start_time_s=start_time_s,
                dt_s=dt_s,
                ground_speed_mps=speed_mps,
                landing_radius_m=landing_radius_m,
            )
            estimate = estimates[destination_name]
            records.append(
                {
                    "scenario": scenario,
                    "state_id": state_id,
                    "seed": seed,
                    "sampling_mode": sampling_mode,
                    "anchor_destination": anchor_destination_name,
                    "destination": destination_name,
                    "x_m": float(position[0]),
                    "y_m": float(position[1]),
                    "true_soc": true_soc,
                    "estimated_soc": estimated_soc,
                    "start_time_s": start_time_s,
                    "predicted_safe_probability": estimate.p_safe,
                    "predicted_ci_low": estimate.ci_low,
                    "predicted_ci_high": estimate.ci_high,
                    "safe_arrival": outcome.safe_arrival,
                    "final_soc": outcome.final_soc,
                    "truth_steps": outcome.steps,
                }
            )

    return records


def _calibration_summary(
    rows: list[dict[str, object]],
    *,
    n_bins: int,
) -> dict[str, object]:
    probabilities = [
        float(row["predicted_safe_probability"])
        for row in rows
    ]
    outcomes = [bool(row["safe_arrival"]) for row in rows]
    low_extreme = sum(probability <= 0.05 for probability in probabilities)
    high_extreme = sum(probability >= 0.95 for probability in probabilities)
    intermediate = len(probabilities) - low_extreme - high_extreme
    sampling_modes: dict[str, int] = defaultdict(int)
    for row in rows:
        sampling_modes[str(row["sampling_mode"])] += 1

    return {
        "n": len(rows),
        "empirical_safe_arrival_rate": sum(outcomes) / len(outcomes),
        "mean_predicted_probability": sum(probabilities) / len(probabilities),
        "probability_coverage": {
            "p_le_0_05": low_extreme,
            "p_between_0_05_and_0_95": intermediate,
            "p_ge_0_95": high_extreme,
            "intermediate_fraction": intermediate / len(probabilities),
        },
        "sampling_modes": dict(sorted(sampling_modes.items())),
        "brier_score": brier_score(probabilities, outcomes),
        "expected_calibration_error": expected_calibration_error(
            probabilities,
            outcomes,
            n_bins=n_bins,
        ),
        "maximum_calibration_error": maximum_calibration_error(
            probabilities,
            outcomes,
            n_bins=n_bins,
        ),
        "bins": [
            asdict(item)
            for item in reliability_bins(
                probabilities,
                outcomes,
                n_bins=n_bins,
            )
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--config",
        action="append",
        required=True,
        help="Repeat for each matched or mismatch YAML scenario.",
    )
    parser.add_argument(
        "--output-dir",
        default="results/calibration-benchmark",
    )
    parser.add_argument(
        "--states",
        type=int,
        help="Override calibration states per scenario.",
    )
    parser.add_argument("--bins", type=int, default=10)
    args = parser.parse_args()

    if args.states is not None and args.states <= 0:
        raise ValueError("--states must be positive")
    if args.bins <= 0:
        raise ValueError("--bins must be positive")

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    records: list[dict[str, object]] = []
    for item in args.config:
        records.extend(
            _scenario_records(
                Path(item),
                states_override=args.states,
            )
        )

    dataset_path = output_dir / "calibration_trials.csv"
    fieldnames = list(records[0])
    with dataset_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(records)

    grouped: dict[str, list[dict[str, object]]] = defaultdict(list)
    for row in records:
        grouped[str(row["scenario"])].append(row)

    report = {
        scenario: _calibration_summary(rows, n_bins=args.bins)
        for scenario, rows in sorted(grouped.items())
    }
    with (output_dir / "calibration_report.json").open(
        "w",
        encoding="utf-8",
    ) as handle:
        json.dump(report, handle, indent=2, sort_keys=True)

    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
