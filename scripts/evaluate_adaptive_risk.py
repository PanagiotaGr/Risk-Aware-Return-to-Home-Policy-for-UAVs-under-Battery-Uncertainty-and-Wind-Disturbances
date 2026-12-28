"""Controlled pre-decision adaptation experiment; not a closed-loop flight test."""

from dataclasses import replace

import numpy as np

from risk_rth.estimation.adaptive_battery import AdaptiveBatteryObserver
from risk_rth.estimation.adaptive_energy import AdaptiveEnergyObserver
from risk_rth.estimation.adaptive_risk import AdaptiveRiskEstimator
from risk_rth.estimation.adaptive_wind import AdaptiveWindObserver
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.uncertainty.step_energy import StepEnergyRiskEstimator

VARIANTS = {
    "baseline": (False, False, False),
    "battery": (True, False, False),
    "energy": (False, True, False),
    "wind": (False, False, True),
    "joint": (True, True, True),
}


def experiment(repeats=20, seed=41000, samples=256, detailed=False, noise=False):
    if repeats <= 0:
        raise ValueError("repeats must be positive")
    battery = BatteryModel(capacity_wh=30, soc_noise_std=0.03)
    energy = EnergyModel()
    wind = WindModel(std_mps=0.5)
    estimator = StepEnergyRiskEstimator(n_samples=samples)
    losses = {name: [] for name in VARIANTS}
    trials = []
    for i in range(repeats):
        rng = np.random.default_rng(seed + i)
        sensor_rng = np.random.default_rng(np.random.SeedSequence([seed, i, 1]))
        health = rng.uniform(0.6, 1.0)
        scale = rng.uniform(1.0, 1.5)
        bias = rng.uniform(0.0, 5.0)
        truth_energy = replace(energy, base_wh_per_m=energy.base_wh_per_m * scale)
        truth_wind = replace(wind, mean_xy_mps=(bias, 0.0))
        adapters = {
            name: AdaptiveRiskEstimator(
                AdaptiveBatteryObserver(battery, 0.8),
                AdaptiveWindObserver(wind),
                AdaptiveEnergyObserver(energy),
                estimator,
            )
            for name in VARIANTS
        }
        anchor = rng.uniform(0.25, 0.85)
        for adapter in adapters.values():
            adapter.battery = AdaptiveBatteryObserver(battery, anchor)
        cumulative = 0.0
        meter = 0.0
        ground = np.array([8.0, 0.0])
        for t in range(20):
            actual_wind = truth_wind.sample(1, rng, t)[0]
            air = ground - actual_wind
            predicted = energy.step_energy_wh(ground, actual_wind, 1.0)
            measured = truth_energy.step_energy_wh(ground, actual_wind, 1.0)
            cumulative += measured
            soc = max(0.0, anchor - cumulative / (30 * health))
            observed_soc = soc
            if noise:
                observed_soc = float(np.clip(soc + sensor_rng.normal(0, 0.02), 0, 1))
            if noise:
                air = air + sensor_rng.normal(0, 0.5, size=2)
                measured *= max(0.01, 1 + sensor_rng.normal(0, 0.05))
                predicted = energy.step_energy_wh(ground, ground - air, 1.0)
            meter += measured
            for name, (b, e, w) in VARIANTS.items():
                adapter = adapters[name]
                if b:
                    adapter.battery.update(observed_soc, meter)
                if e:
                    adapter.energy.update(predicted, measured)
                if w:
                    adapter.wind.update(tuple(ground), tuple(air), float(t))
        position = np.array([160.0, 0.0])
        home = np.zeros(2)
        realized = sum(
            truth_energy.step_energy_wh(-ground, truth_wind.sample(1, rng, 20 + t)[0], 1.0)
            for t in range(20)
        )
        event = realized <= max(0.0, soc - battery.reserve_soc) * 30 * health
        row = {"seed": seed + i, "event": int(event), "probabilities": {}}
        for name, adapter in adapters.items():
            result = adapter.estimate(
                position, home, observed_soc, np.random.default_rng(seed + i), 20.0
            )
            losses[name].append((result.p_safe - float(event)) ** 2)
            row["probabilities"][name] = result.p_safe
        trials.append(row)
    scores = {name: float(np.mean(values)) for name, values in losses.items()}
    if detailed:
        return {"brier": scores, "trials": trials}
    return scores


if __name__ == "__main__":
    print(experiment())
