"""Paired synthetic round-trip benchmark with separate physical truth."""

import argparse
import json
from dataclasses import replace
from itertools import product
from pathlib import Path

from risk_rth.estimation.adaptive_battery import AdaptiveBatteryObserver
from risk_rth.estimation.adaptive_energy import AdaptiveEnergyObserver
from risk_rth.estimation.adaptive_risk import AdaptiveRiskEstimator
from risk_rth.estimation.adaptive_wind import AdaptiveWindObserver
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.adaptive_supervisor import AdaptiveMissionSupervisor
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.sequential_policy import SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.simulation.battery_truth import BatteryTruth
from risk_rth.simulation.frozen_wind import FrozenWind
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from risk_rth.uncertainty.step_energy import StepEnergyRiskEstimator


def experiment(repeats=3, samples=512, seed=42000):
    if repeats < 1:
        raise ValueError("repeats must be positive")
    config = SimulatorConfig(
        target_xy_m=(600.0, 0.0), initial_soc=0.8, require_round_trip=True
    )
    battery, wind, energy = BatteryModel(), WindModel(), EnergyModel()
    rows = []
    cells = product((0.6, 0.8, 1.0), (0.0, 2.0, 5.0), (1.0, 1.2, 1.5), (0.01, 0.05, 0.1))
    for cell, (health, bias, scale, risk) in enumerate(cells):
        for rep in range(repeats):
            pair_seed = seed + cell * repeats + rep
            frozen = FrozenWind.generate(
                replace(wind, mean_xy_mps=(bias, 0.0)),
                config.dt_s,
                int(config.max_time_s / config.dt_s),
                pair_seed,
            )
            for name in ("static", "joint"):
                estimator = StepEnergyRiskEstimator(n_samples=samples)
                supervisor = RiskAwareMissionSupervisor(
                    RiskAwareDestinationSelector(estimator=estimator),
                    SequentialRiskPolicy(safe_return_threshold=1 - risk),
                )
                wrapper = None
                if name == "joint":
                    wrapper = AdaptiveMissionSupervisor(
                        AdaptiveRiskEstimator(
                            AdaptiveBatteryObserver(battery, config.initial_soc),
                            AdaptiveWindObserver(wind),
                            AdaptiveEnergyObserver(energy),
                            estimator,
                        ),
                        supervisor,
                    )
                simulator = MissionSimulator2D(
                    config,
                    battery,
                    wind,
                    energy,
                    seed=pair_seed,
                    frozen_wind=frozen,
                    battery_truth=BatteryTruth(health=health),
                    truth_energy=replace(energy, base_wh_per_m=energy.base_wh_per_m * scale),
                )
                result = simulator.run_supervised(supervisor, adaptive_supervisor=wrapper)
                rows.append(
                    {
                        "policy": name,
                        "seed": pair_seed,
                        "health": health,
                        "wind_bias": bias,
                        "energy_scale": scale,
                        "risk": risk,
                        "wind_sha256": frozen.sha256,
                        "termination": result.termination_reason,
                        "target_reached": result.target_reached,
                        "destination": result.terminal_destination,
                        "reserve_preserved": result.reserve_preserved,
                        "remaining_soc": result.remaining_soc,
                        "trigger_s": result.rth_trigger_time_s,
                    }
                )
    return {"scope": "synthetic ideal telemetry", "samples": samples, "trials": rows}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--samples", type=int, default=512)
    args = parser.parse_args()
    report = experiment(args.repeats, args.samples)
    path = Path("results/adaptive-closed-loop/report.json")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(report, indent=2, allow_nan=False))
