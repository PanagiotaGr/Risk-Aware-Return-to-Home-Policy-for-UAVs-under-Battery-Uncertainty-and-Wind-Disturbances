"""Run controlled RTH simulation experiments from YAML."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

from risk_rth.evaluation.metrics import summarize_results
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.factory import build_policy
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from risk_rth.utils.config import load_yaml
from risk_rth.visualization.plots import plot_timeseries, plot_trajectory, plot_wind_timeseries


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/experiments/nominal.yaml")
    parser.add_argument("--output-dir", default="results/controlled")
    args = parser.parse_args()

    cfg = load_yaml(args.config)
    output_dir = Path(args.output_dir) / str(cfg.get("name", "experiment"))
    figures_dir = output_dir / "figures"
    output_dir.mkdir(parents=True, exist_ok=True)

    sim_cfg = SimulatorConfig(**cfg.get("simulation", {}))
    battery_cfg = cfg.get("battery", {})
    wind_cfg = cfg.get("wind", {})
    energy_cfg = cfg.get("energy", {})

    battery = BatteryModel(**battery_cfg)
    wind = WindModel(**wind_cfg)
    energy = EnergyModel(**energy_cfg)

    # Optional policy-belief overrides allow controlled model-mismatch studies.
    # Any field not overridden inherits the simulator truth configuration.
    belief_battery = BatteryModel(**{**battery_cfg, **cfg.get("belief_battery", {})})
    belief_wind = WindModel(**{**wind_cfg, **cfg.get("belief_wind", {})})
    belief_energy = EnergyModel(**{**energy_cfg, **cfg.get("belief_energy", {})})

    policy_cfg = cfg.get("policy", {})
    policy = build_policy(str(policy_cfg.get("name", "risk_aware_mc")), policy_cfg)

    trials = int(cfg.get("trials", 1))
    seed = int(cfg.get("seed", 7))
    results = []
    for i in range(trials):
        simulator = MissionSimulator2D(
            sim_cfg,
            battery,
            wind,
            energy,
            seed=seed + i,
            belief_battery=belief_battery,
            belief_wind=belief_wind,
            belief_energy=belief_energy,
        )
        results.append(simulator.run(policy))

    metrics = summarize_results(results)
    with (output_dir / "metrics.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(metrics))
        writer.writeheader()
        writer.writerow(metrics)

    representative = results[0]
    if representative.history:
        plot_trajectory(representative.history, figures_dir / "trajectory.png")
        plot_timeseries(
            representative.history, "soc", "battery_soc", figures_dir / "battery_soc.png"
        )
        plot_timeseries(
            representative.history,
            "p_safe",
            "estimated safe-return probability",
            figures_dir / "p_safe.png",
        )
        plot_wind_timeseries(representative.history, figures_dir / "wind.png")

    print(metrics)


if __name__ == "__main__":
    main()
