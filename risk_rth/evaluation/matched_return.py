"""Counterfactual energy-reserve validation of a direct-return forecast.

A forecast is evaluated from its own pre-return state, not against the outcome
of a possibly different mission action. This is a synthetic 2D experiment.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.simulation.frozen_wind import FrozenWind
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


@dataclass(frozen=True)
class ReturnCase:
    position_xy_m: tuple[float, float]
    destination_xy_m: tuple[float, float]
    estimated_soc: float
    decision_time_s: float = 0.0
    dt_s: float = 1.0
    speed_mps: float = 8.0

    def velocities(self) -> np.ndarray:
        delta = np.asarray(self.destination_xy_m) - np.asarray(self.position_xy_m)
        if (
            delta.shape != (2,)
            or not np.all(np.isfinite(delta))
            or not np.isfinite(self.dt_s)
            or not np.isfinite(self.speed_mps)
            or not np.isfinite(self.decision_time_s)
            or self.decision_time_s < 0
            or self.dt_s <= 0
            or self.speed_mps <= 0
            or not 0 <= self.estimated_soc <= 1
        ):
            raise ValueError("invalid return state")
        distance = float(np.linalg.norm(delta))
        if distance == 0:
            return np.empty((0, 2))
        step_distance = self.speed_mps * self.dt_s
        steps = int(np.ceil(distance / step_distance))
        lengths = np.minimum(step_distance, distance - np.arange(steps) * step_distance)
        return lengths[:, None] * (delta / distance)[None, :] / self.dt_s


def route_energy(velocities: np.ndarray, winds: np.ndarray, dt_s: float, energy: EnergyModel):
    """Vectorized equivalent of EnergyModel.step_energy_wh, over the final two axes."""
    airspeed = np.linalg.norm(velocities - winds, axis=-1)
    return np.sum(energy.base_wh_per_m * airspeed * dt_s * (1 + 0.01 * airspeed**2), axis=-1)


def evaluate_case(
    case: ReturnCase,
    battery: BatteryModel,
    wind: WindModel,
    energy: EnergyModel,
    seed: int,
    samples: int = 256,
) -> dict:
    """Compare legacy and step-energy forecasts with one independent realized event."""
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
    sampled_available = battery.sample_available_energy_wh(
        case.estimated_soc, samples, route_rng
    )
    sampled_required = route_energy(velocities, sampled_wind, case.dt_s, energy)
    route = estimator.assess_energy_samples(sampled_required, sampled_available)

    # Realization is drawn independently of both forecasts; future truth is not
    # passed to either estimator. All steps are evaluated to the exact destination.
    realized_wind = truth_rng.normal(means, wind.std_mps)
    realized_available = float(
        battery.sample_available_energy_wh(case.estimated_soc, 1, truth_rng)[0]
    )
    actual = float(
        sum(
            energy.step_energy_wh(v, w, case.dt_s)
            for v, w in zip(velocities, realized_wind, strict=True)
        )
    )
    truth_hash = (
        FrozenWind(case.dt_s, tuple(map(tuple, realized_wind.tolist()))).sha256
        if steps
        else None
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
