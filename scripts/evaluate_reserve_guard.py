"""Paired ablation of continuation reserve guard, with no estimator changes."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from dataclasses import replace
from pathlib import Path

from risk_rth.evaluation.benchmark import TrialRecord, make_trial_record
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.sequential_policy import SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.simulation.battery_truth import BatteryTruth
from risk_rth.simulation.frozen_wind import FrozenWind
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from risk_rth.uncertainty.step_energy import StepEnergyRiskEstimator
from risk_rth.utils.config import load_yaml
from scripts.analyze_policy_results import paired_report

BASELINE = "step_energy_unguarded"
CANDIDATE = "step_energy_guarded"
GATE_ONLY = "step_energy_guard_gate_only"
BUFFER_WH = 1.0
CONFIGS = (
    "wind_matched_control",
    "wind_combined_mismatch",
    "battery_aged",
    "battery_soc_bias",
    "battery_wind_joint",
)


def run_scenario(
    config: dict, trials: int, truth_dir: Path, include_gate_only: bool = False
) -> list[TrialRecord]:
    if trials <= 0:
        raise ValueError("positive trial count required")
    sim = SimulatorConfig(**config["simulation"])
    if not sim.require_round_trip:
        raise ValueError("round-trip mode required")
    battery = BatteryModel(**config["battery"])
    battery_params = config.get("battery_truth")
    battery_truth = None
    if battery_params is not None:
        battery_truth = BatteryTruth(**{"health": battery.health, **battery_params})
    wind = WindModel(**config["wind"])
    wind_params = dict(config["wind"])
    overrides = dict(config.get("wind_truth", {}))
    correlation_time = overrides.pop("correlation_time_s", None)
    wind_params.update(overrides)
    physical_wind = WindModel(**wind_params)
    policy = config["policy"]
    sites = config.get("alternate_sites", {})
    steps = int(sim.max_time_s / sim.dt_s)
    records = []
    arms = [(BASELINE, None, True), (CANDIDATE, BUFFER_WH, True)]
    if include_gate_only:
        arms.append((GATE_ONLY, BUFFER_WH, False))
    for seed in range(int(config["seed"]), int(config["seed"]) + trials):
        if correlation_time is None:
            truth = FrozenWind.generate(physical_wind, sim.dt_s, steps, seed)
        else:
            truth = FrozenWind.correlated(physical_wind, sim.dt_s, steps, seed, correlation_time)
        truth.save(truth_dir)
        for name, buffer, score_residual in arms:
            estimator = StepEnergyRiskEstimator(
                n_samples=int(policy["mc_samples"]),
                dt_s=sim.dt_s,
                speed_mps=sim.cruise_speed_mps,
            )
            supervisor = RiskAwareMissionSupervisor(
                selector=RiskAwareDestinationSelector(
                    minimum_safe_probability=float(policy["tau"]), estimator=estimator
                ),
                policy=SequentialRiskPolicy(
                    safe_return_threshold=float(policy["tau"]),
                    minimum_reserve_wh=float(policy.get("minimum_reserve_wh", 5.0)),
                ),
                continuation_buffer_wh=buffer,
                score_return_residual=score_residual,
            )
            simulator = MissionSimulator2D(
                sim,
                battery,
                wind,
                EnergyModel(**config.get("energy", {})),
                seed=seed,
                frozen_wind=truth,
                battery_truth=battery_truth,
            )
            result = simulator.run_supervised(supervisor, alternate_sites=sites)
            consumed = simulator.consumed_wind_steps
            if consumed != list(range(len(consumed))):
                raise RuntimeError("noncontiguous wind consumption")
            row = make_trial_record(str(config["name"]), seed, result, truth.sha256, len(consumed))
            records.append(replace(row, policy=name))
    return records


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=20)
    parser.add_argument("--include-gate-only", action="store_true")
    parser.add_argument("--output-dir", type=Path, default=Path("results/reserve-guard"))
    args = parser.parse_args()
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)
    truth_dir = output / "truth"
    snapshots = []
    records = []
    for name in CONFIGS:
        path = Path("configs/experiments") / (name + ".yaml")
        cfg = load_yaml(path)
        snapshots.append(
            {
                "path": str(path),
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                "parameters": cfg,
            }
        )
        records.extend(run_scenario(cfg, args.trials, truth_dir, args.include_gate_only))
    dataset = output / "trials.csv"
    with dataset.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(TrialRecord.__dataclass_fields__))
        writer.writeheader()
        writer.writerows(row.as_csv_row() for row in records)
    with dataset.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    report = {
        "buffer_wh": BUFFER_WH,
        "trials_per_scenario": args.trials,
        "rows": len(rows),
        "config_snapshots": snapshots,
        "comparison": paired_report(rows, CANDIDATE, BASELINE, truth_dir),
    }
    if args.include_gate_only:
        report["gate_only_vs_unguarded"] = paired_report(rows, GATE_ONLY, BASELINE, truth_dir)
        report["gate_only_vs_guarded"] = paired_report(rows, GATE_ONLY, CANDIDATE, truth_dir)
    (output / "report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    printable = {key: value for key, value in report.items() if key != "config_snapshots"}
    print(json.dumps(printable, indent=2))


if __name__ == "__main__":
    main()
