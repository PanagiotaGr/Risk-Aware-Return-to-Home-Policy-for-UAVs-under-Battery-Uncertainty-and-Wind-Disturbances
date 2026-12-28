"""Counterfactual energy-reserve validation of a direct-return forecast.

A forecast is evaluated from its own pre-return state, not against the outcome
of a possibly different mission action. This is a synthetic 2D experiment.
"""

from __future__ import annotations

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.simulation.frozen_wind import FrozenWind
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator
from risk_rth.uncertainty.step_energy import ReturnCase, route_energy


def evaluate_case(
    case: ReturnCase,
    battery: BatteryModel,
    wind: WindModel,
    energy: EnergyModel,
    seed: int,
    samples: int = 256,
    *,
    truth_battery: BatteryModel | None = None,
    truth_wind: WindModel | None = None,
    truth_energy: EnergyModel | None = None,
) -> dict:
    """Compare forecasts against independent truth, optionally under model mismatch."""
    truth_battery = battery if truth_battery is None else truth_battery
    truth_wind = wind if truth_wind is None else truth_wind
    truth_energy = energy if truth_energy is None else truth_energy
    velocities = case.velocities()
    steps = len(velocities)
    estimator = MonteCarloRiskEstimator(n_samples=samples)
    legacy_rng, route_rng, truth_rng = [
        np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(3)
    ]
    legacy = estimator.estimate(
        np.asarray(case.position_xy_m),
        np.asarray(case.destination_xy_m),
        case.estimated_soc,
        battery,
        wind,
        energy,
        legacy_rng,
        case.decision_time_s,
    )
    means = np.asarray(
        [wind.deterministic(case.decision_time_s + i * case.dt_s) for i in range(steps)]
    ).reshape(steps, 2)
    sampled_wind = route_rng.normal(means, wind.std_mps, size=(samples, steps, 2))
    sampled_available = battery.sample_available_energy_wh(case.estimated_soc, samples, route_rng)
    sampled_required = route_energy(velocities, sampled_wind, case.dt_s, energy)
    route = estimator.assess_energy_samples(sampled_required, sampled_available)

    # Realization is drawn independently of both forecasts; future truth is not
    # passed to either estimator. All steps are evaluated to the exact destination.
    truth_means = np.asarray(
        [truth_wind.deterministic(case.decision_time_s + i * case.dt_s) for i in range(steps)]
    ).reshape(steps, 2)
    realized_wind = truth_rng.normal(truth_means, truth_wind.std_mps)
    realized_available = float(
        truth_battery.sample_available_energy_wh(case.estimated_soc, 1, truth_rng)[0]
    )
    actual = float(
        sum(
            truth_energy.step_energy_wh(v, w, case.dt_s)
            for v, w in zip(velocities, realized_wind, strict=True)
        )
    )
    truth_hash = (
        FrozenWind(case.dt_s, tuple(map(tuple, realized_wind.tolist()))).sha256 if steps else None
    )
    return {
        "seed": seed,
        "decision_time_s": case.decision_time_s,
        "position_xy_m": list(case.position_xy_m),
        "destination_xy_m": list(case.destination_xy_m),
        "estimated_soc": case.estimated_soc,
        "steps": steps,
        "truth_wind_sha256": truth_hash,
        "available_wh": realized_available,
        "required_wh": actual,
        "reserve_event": actual <= realized_available,
        "legacy_p": legacy.p_safe,
        "legacy_ci_low": legacy.ci_low,
        "route_p": route.p_safe,
        "route_ci_low": route.ci_low,
    }
