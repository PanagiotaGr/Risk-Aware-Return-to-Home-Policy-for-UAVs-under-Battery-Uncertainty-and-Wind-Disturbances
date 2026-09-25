"""Run multiple RTH policies on identical scenario-seed pairs.

The output is a long-form CSV with one row per (scenario, seed, policy). This is
the canonical input for ``scripts/analyze_policy_results.py``.
"""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import replace
import platform
import subprocess
import sys
from pathlib import Path

from risk_rth.evaluation.benchmark import TrialRecord, make_trial_record
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import (
    NearestAlternateDestinationSelector,
    RiskAwareDestinationSelector,
)
from risk_rth.planning.factory import build_policy
from risk_rth.planning.sequential_policy import SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator
from risk_rth.utils.config import load_yaml

DEFAULT_POLICIES = (
    "fixed_battery_threshold",
    "distance_based_rth",
    "deterministic_energy_estimate",
    "risk_aware_mc",
    "risk_aware_home_lcb",
    "risk_aware_multi_destination",
    "nearest_alternate",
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
    threshold = float(source_policy_cfg.get("tau", 0.95))
    estimator = MonteCarloRiskEstimator(
        n_samples=int(source_policy_cfg.get("mc_samples", 512))
    )

    if policy_name == "risk_aware_home_lcb":
        result = simulator.run_risk_aware_recovery(
            RiskAwareDestinationSelector(
                minimum_safe_probability=threshold,
                estimator=estimator,
            ),
            alternate_sites={},
        )
        return replace(result, policy_name=policy_name)

    if policy_name == "risk_aware_multi_destination":
        result = simulator.run_risk_aware_recovery(
            RiskAwareDestinationSelector(
                minimum_safe_probability=threshold,
                estimator=estimator,
            ),
            alternate_sites=alternate_sites,
        )
        return replace(result, policy_name=policy_name)

    if policy_name == "nearest_alternate":
        result = simulator.run_risk_aware_recovery(
            NearestAlternateDestinationSelector(
                minimum_safe_probability=threshold,
                estimator=estimator,
            ),
            alternate_sites=alternate_sites,
        )
        return replace(result, policy_name=policy_name)

    if policy_name != "sequential_risk_supervisor":
        policy = build_policy(policy_name, _policy_config(policy_name, source_policy_cfg))
        return simulator.run(policy)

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
    return simulator.run_supervised(supervisor, alternate_sites=alternate_sites)


def run_config(config_path: Path, policies: list[str], trials: int | None) -> list[TrialRecord]:
    cfg = load_yaml(config_path)
    scenario = str(cfg.get("name", config_path.stem))
    n_trials = int(trials if trials is not None else cfg.get("trials", 1))
    seed0 = int(cfg.get("seed", 7))

    sim_cfg = SimulatorConfig(**cfg.get("simulation", {}))
    battery_cfg = cfg.get("battery", {})
    wind_cfg = cfg.get("wind", {})
    energy_cfg = cfg.get("energy", {})
    belief_battery_cfg = {**battery_cfg, **cfg.get("belief_battery", {})}
    belief_wind_cfg = {**wind_cfg, **cfg.get("belief_wind", {})}
    belief_energy_cfg = {**energy_cfg, **cfg.get("belief_energy", {})}
    source_policy_cfg = cfg.get("policy", {})
    alternate_sites = {
        str(name): tuple(float(value) for value in xy)
        for name, xy in cfg.get("alternate_sites", {}).items()
    }

    records: list[TrialRecord] = []
    for offset in range(n_trials):
        seed = seed0 + offset
        for policy_name in policies:
            # Recreate all mutable/stochastic components for every policy while
            # retaining the same seed and scenario definition for paired trials.
            simulator = MissionSimulator2D(
                sim_cfg,
                BatteryModel(**battery_cfg),
                WindModel(**wind_cfg),
                EnergyModel(**energy_cfg),
                seed=seed,
                belief_battery=BatteryModel(**belief_battery_cfg),
                belief_wind=WindModel(**belief_wind_cfg),
                belief_energy=EnergyModel(**belief_energy_cfg),
            )
            result = _run_policy(
                policy_name,
                simulator,
                source_policy_cfg,
                alternate_sites,
            )
            records.append(make_trial_record(scenario, seed, result))
    return records


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--config", action="append", required=True, help="Repeat for each YAML scenario"
    )
    parser.add_argument("--output-dir", default="results/benchmark")
    parser.add_argument("--trials", type=int, help="Override trials per scenario")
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
        records.extend(run_config(config_path, policies, args.trials))

    dataset_path = output_dir / "policy_trials.csv"
    fieldnames = list(TrialRecord.__dataclass_fields__)
    with dataset_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(record.as_csv_row() for record in records)

    manifest = {
        "schema_version": 1,
        "dataset": str(dataset_path),
        "configs": [str(path) for path in config_paths],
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
            ],
            check=True,
        )

    print(json.dumps(manifest, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
