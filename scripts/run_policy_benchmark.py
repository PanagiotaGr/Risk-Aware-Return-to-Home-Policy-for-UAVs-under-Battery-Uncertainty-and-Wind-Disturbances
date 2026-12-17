"""Run multiple RTH policies on identical scenario-seed pairs.

The output is a long-form CSV with one row per (scenario, seed, policy). This is
the canonical input for ``scripts/analyze_policy_results.py``.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import platform
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

from risk_rth.estimation.adaptive_battery import AdaptiveBatteryObserver
from risk_rth.evaluation.benchmark import TrialRecord, make_trial_record
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.factory import build_policy
from risk_rth.planning.sequential_policy import SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.simulation.battery_truth import BatteryTruth
from risk_rth.simulation.frozen_wind import FrozenWind
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator
from risk_rth.uncertainty.step_energy import StepEnergyRiskEstimator
from risk_rth.utils.config import load_yaml

DEFAULT_POLICIES = (
    "fixed_battery_threshold",
    "distance_based_rth",
    "deterministic_energy_estimate",
    "risk_aware_mc",
    "sequential_risk_supervisor",
)


def _git_revision() -> str | None:
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True, stderr=subprocess.DEVNULL
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def _policy_config(name: str, source: dict) -> dict:
    """Retain shared policy parameters while selecting a benchmark policy."""

    config = dict(source)
    config["name"] = name
    return config


def _run_policy(
    policy_name: str,
    simulator: MissionSimulator2D,
    source_policy_cfg: dict,
    alternate_sites: dict[str, tuple[float, float]],
):
    if policy_name not in {
        "sequential_risk_supervisor",
        "sequential_step_energy",
        "sequential_adaptive_step_energy",
    }:
        if simulator.config.require_round_trip:
            raise ValueError("round-trip endpoint mode supports sequential policies only")
        policy = build_policy(policy_name, _policy_config(policy_name, source_policy_cfg))
        return simulator.run(policy)

    threshold = float(source_policy_cfg.get("tau", 0.95))
    samples = int(source_policy_cfg.get("mc_samples", 512))
    estimator = (
        StepEnergyRiskEstimator(
            n_samples=samples,
            dt_s=simulator.config.dt_s,
            speed_mps=simulator.config.cruise_speed_mps,
        )
        if policy_name in {"sequential_step_energy", "sequential_adaptive_step_energy"}
        else MonteCarloRiskEstimator(n_samples=samples)
    )
    supervisor = RiskAwareMissionSupervisor(
        selector=RiskAwareDestinationSelector(
            minimum_safe_probability=threshold,
            estimator=estimator,
        ),
        policy=SequentialRiskPolicy(
            safe_return_threshold=threshold,
            minimum_reserve_wh=float(source_policy_cfg.get("minimum_reserve_wh", 5.0)),
        ),
    )
    observer = None
    if policy_name == "sequential_adaptive_step_energy":
        if "battery_anchor_soc" not in source_policy_cfg:
            raise ValueError("adaptive policy requires an independent battery_anchor_soc")
        observer = AdaptiveBatteryObserver(
            simulator.battery, float(source_policy_cfg["battery_anchor_soc"])
        )
    result = simulator.run_supervised(
        supervisor, alternate_sites=alternate_sites, battery_observer=observer
    )
    return replace(result, policy_name=policy_name)


def run_config(
    config_path: Path,
    policies: list[str],
    trials: int | None,
    truth_dir: Path | None = None,
) -> list[TrialRecord]:
    cfg = load_yaml(config_path)
    scenario = str(cfg.get("name", config_path.stem))
    n_trials = int(trials if trials is not None else cfg.get("trials", 1))
    seed0 = int(cfg.get("seed", 7))

    sim_cfg = SimulatorConfig(**cfg.get("simulation", {}))
    battery_cfg = cfg.get("battery", {})
    battery_truth_cfg = cfg.get("battery_truth")
    battery_truth = None
    if battery_truth_cfg is not None:
        if truth_dir is None:
            raise ValueError("battery_truth requires frozen wind mode")
        parameters = {"health": battery_cfg.get("health", 1.0), **battery_truth_cfg}
        battery_truth = BatteryTruth(**parameters)
    wind_cfg = cfg.get("wind", {})
    truth_cfg = cfg.get("wind_truth")
    if truth_cfg is not None and truth_dir is None:
        raise ValueError("wind_truth requires frozen wind mode")
    energy_cfg = cfg.get("energy", {})
    source_policy_cfg = cfg.get("policy", {})
    alternate_sites = {
        str(name): tuple(float(value) for value in xy)
        for name, xy in cfg.get("alternate_sites", {}).items()
    }

    records: list[TrialRecord] = []
    for offset in range(n_trials):
        seed = seed0 + offset
        truth = None
        if truth_dir is not None:
            truth_parameters = dict(wind_cfg)
            overrides = dict(truth_cfg or {})
            correlation_time = overrides.pop("correlation_time_s", None)
            truth_parameters.update(overrides)
            model = WindModel(**truth_parameters)
            steps = int(sim_cfg.max_time_s / sim_cfg.dt_s)
            if correlation_time is None:
                truth = FrozenWind.generate(model, sim_cfg.dt_s, steps, seed)
            else:
                truth = FrozenWind.correlated(
                    model, sim_cfg.dt_s, steps, seed, float(correlation_time)
                )
            truth.save(truth_dir)
        for policy_name in policies:
            # Recreate all mutable/stochastic components for every policy while
            # retaining the same seed and scenario definition for paired trials.
            simulator = MissionSimulator2D(
                sim_cfg,
                BatteryModel(**battery_cfg),
                WindModel(**wind_cfg),
                EnergyModel(**energy_cfg),
                seed=seed,
                frozen_wind=truth,
                battery_truth=battery_truth,
            )
            result = _run_policy(
                policy_name,
                simulator,
                source_policy_cfg,
                alternate_sites,
            )
            consumed = simulator.consumed_wind_steps
            if truth is not None and consumed != list(range(len(consumed))):
                raise RuntimeError("noncontiguous exogenous wind consumption")
            records.append(
                make_trial_record(
                    scenario,
                    seed,
                    result,
                    truth_sha256=truth.sha256 if truth is not None else None,
                    truth_consumed_steps=len(consumed) if truth is not None else None,
                )
            )
    return records


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--config", action="append", required=True, help="Repeat for each YAML scenario"
    )
    parser.add_argument("--output-dir", default="results/benchmark")
    parser.add_argument("--trials", type=int, help="Override trials per scenario")
    parser.add_argument(
        "--frozen-wind", action="store_true", help="Use paired stochastic wind truth"
    )
    parser.add_argument(
        "--policy", action="append", dest="policies", help="Repeat to select policies"
    )
    parser.add_argument("--analyze", action="store_true", help="Generate evaluation_report.json")
    parser.add_argument("--candidate", default="sequential_risk_supervisor")
    parser.add_argument("--baseline", default="fixed_battery_threshold")
    args = parser.parse_args()

    policies = args.policies or list(DEFAULT_POLICIES)
    if len(set(policies)) != len(policies):
        raise ValueError("Policies must be unique")
    if args.trials is not None and args.trials <= 0:
        raise ValueError("--trials must be positive")

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    records: list[TrialRecord] = []
    config_paths = [Path(item) for item in args.config]
    for config_path in config_paths:
        truth_dir = output_dir / "truth" if args.frozen_wind else None
        records.extend(run_config(config_path, policies, args.trials, truth_dir))

    dataset_path = output_dir / "policy_trials.csv"
    fieldnames = list(TrialRecord.__dataclass_fields__)
    with dataset_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(record.as_csv_row() for record in records)

    manifest = {
        "schema_version": 3,
        "frozen_wind": args.frozen_wind,
        "dataset": str(dataset_path),
        "configs": [str(path) for path in config_paths],
        "config_snapshots": [
            {
                "path": str(path),
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                "parameters": load_yaml(path),
            }
            for path in config_paths
        ],
        "policies": policies,
        "rows": len(records),
        "trials_override": args.trials,
        "python": sys.version,
        "platform": platform.platform(),
        "git_revision": _git_revision(),
        "command": " ".join(sys.argv),
    }
    with (output_dir / "benchmark_manifest.json").open("w", encoding="utf-8") as handle:
        json.dump(manifest, handle, indent=2, sort_keys=True)

    if args.analyze:
        subprocess.run(
            [
                sys.executable,
                "scripts/analyze_policy_results.py",
                "--input",
                str(dataset_path),
                "--output-dir",
                str(output_dir / "analysis"),
                "--candidate",
                args.candidate,
                "--baseline",
                args.baseline,
                *(["--truth-dir", str(output_dir / "truth")] if args.frozen_wind else []),
            ],
            check=True,
        )

    print(json.dumps(manifest, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
