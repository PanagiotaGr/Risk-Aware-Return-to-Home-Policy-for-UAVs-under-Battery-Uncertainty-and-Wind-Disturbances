"""Model-conditional energy allowance for a finite recovery handover."""

from __future__ import annotations

import math

import numpy as np

from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel


def transition_energy_wh(
    position: np.ndarray,
    home: np.ndarray,
    velocity: np.ndarray,
    horizon_s: float,
    time_s: float,
    wind: WindModel,
    energy: EnergyModel,
) -> float:
    """Approximate continued motion before recovery takes effect.

    Use the current ground velocity and nominal wind, charge energy during
    the delay, and never credit a possible reduction in return cost.
    This is not a guaranteed bound on handover time or flight dynamics.
    """
    position, home, velocity = (np.asarray(v, dtype=float) for v in (position, home, velocity))
    if any(v.shape != (2,) or not np.all(np.isfinite(v)) for v in (position, home, velocity)):
        raise ValueError("finite XY position, home and velocity required")
    if not math.isfinite(horizon_s) or horizon_s < 0:
        raise ValueError("transition horizon must be finite and nonnegative")
    if not math.isfinite(time_s) or time_s < 0:
        raise ValueError("time must be finite and nonnegative")
    if horizon_s == 0:
        return 0.0
    current_wind = wind.deterministic(time_s)
    future_wind = wind.deterministic(time_s + horizon_s)
    projected = position + velocity * horizon_s
    current_return = energy.required_energy_wh(position, home, current_wind)
    future_return = energy.required_energy_wh(projected, home, future_wind)
    delay_energy = energy.step_energy_wh(velocity, current_wind, horizon_s)
    allowance = delay_energy + max(0.0, future_return - current_return)
    if not math.isfinite(allowance):
        raise ValueError("nonfinite transition energy")
    return allowance
