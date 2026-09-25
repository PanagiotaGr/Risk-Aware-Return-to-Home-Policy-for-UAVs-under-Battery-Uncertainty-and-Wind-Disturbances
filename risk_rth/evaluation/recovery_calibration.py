"""Forecast-outcome utilities for safe-arrival calibration experiments.

This module deliberately evaluates a *fixed recovery event*: starting from one
decision state, fly directly to one named recovery destination and ask whether
the destination is reached without consuming the configured battery reserve.
That event matches the energy-feasibility event used by the Monte Carlo
estimator more closely than generic mission-success labels do.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel


@dataclass(frozen=True)
class DirectRecoveryOutcome:
    """Truth-rollout outcome for one fixed recovery destination."""

    safe_arrival: bool
    final_soc: float
    steps: int


def simulate_direct_recovery(
    *,
    position_xy_m: NDArray[np.float64],
    destination_xy_m: NDArray[np.float64],
    initial_soc: float,
    battery: BatteryModel,
    wind: WindModel,
    energy: EnergyModel,
    rng: np.random.Generator,
    start_time_s: float = 0.0,
    dt_s: float = 1.0,
    ground_speed_mps: float = 8.0,
    landing_radius_m: float = 5.0,
) -> DirectRecoveryOutcome:
    """Execute a direct truth rollout for a calibration forecast.

    Safe arrival means reaching the destination while preserving the truth
    battery model's configured reserve SoC. The simulator truth wind is sampled
    at every execution step.
    """

    if dt_s <= 0.0:
        raise ValueError("dt_s must be positive")
    if ground_speed_mps <= 0.0:
        raise ValueError("ground_speed_mps must be positive")
    if landing_radius_m < 0.0:
        raise ValueError("landing_radius_m must be non-negative")

    position = np.asarray(position_xy_m, dtype=float).copy()
    destination = np.asarray(destination_xy_m, dtype=float)
    soc = float(np.clip(initial_soc, 0.0, 1.0))

    initial_distance = float(np.linalg.norm(destination - position))
    max_steps = int(np.ceil(initial_distance / (ground_speed_mps * dt_s))) + 2

    for step in range(max_steps):
        delta = destination - position
        distance = float(np.linalg.norm(delta))
        if distance <= landing_radius_m:
            return DirectRecoveryOutcome(
                safe_arrival=soc >= battery.reserve_soc,
                final_soc=soc,
                steps=step,
            )

        if soc < battery.reserve_soc:
            return DirectRecoveryOutcome(
                safe_arrival=False,
                final_soc=soc,
                steps=step,
            )

        step_distance = min(ground_speed_mps * dt_s, distance)
        velocity = delta / max(distance, 1e-12) * (step_distance / dt_s)
        wind_xy = wind.sample(
            1,
            rng,
            time_s=start_time_s + step * dt_s,
        )[0]
        used_wh = energy.step_energy_wh(velocity, wind_xy, dt_s)
        soc = battery.drain_soc(soc, used_wh)
        position = position + velocity * dt_s

    return DirectRecoveryOutcome(
        safe_arrival=False,
        final_soc=soc,
        steps=max_steps,
    )
