"""Low-order wind-aware energy model for controlled return-to-safety studies.

The same directional wind-cost equation is used for route prediction and
simulator step consumption. This makes the matched-model condition internally
consistent. Deliberate prediction errors must be introduced through separate
belief-model parameters rather than through hidden equation differences.

This remains a simulation model, not a platform-identified aerodynamic model.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray


@dataclass(frozen=True)
class EnergyModel:
    """Distance- and wind-adjusted low-order energy-cost model."""

    base_wh_per_m: float = 0.012
    airspeed_mps: float = 8.0
    headwind_gain: float = 0.08
    crosswind_gain: float = 0.03
    safety_factor: float = 1.15

    def __post_init__(self) -> None:
        if self.base_wh_per_m <= 0:
            raise ValueError("base_wh_per_m must be positive")
        if self.airspeed_mps <= 0:
            raise ValueError("airspeed_mps must be positive")
        if self.headwind_gain < 0 or self.crosswind_gain < 0:
            raise ValueError("wind gains must be non-negative")
        if self.safety_factor < 1.0:
            raise ValueError("safety_factor must be at least 1")

    def _wind_multiplier(
        self,
        direction: NDArray[np.float64],
        wind_xy_mps: NDArray[np.float64],
    ) -> float:
        wind_along_motion = float(np.dot(wind_xy_mps, direction))
        headwind = max(0.0, -wind_along_motion)
        crosswind = float(
            np.linalg.norm(wind_xy_mps - wind_along_motion * direction)
        )
        return 1.0 + self.headwind_gain * headwind + self.crosswind_gain * crosswind

    def required_energy_wh(
        self,
        position: NDArray[np.float64],
        home: NDArray[np.float64],
        wind_xy_mps: NDArray[np.float64],
    ) -> float:
        delta = home - position
        distance = float(np.linalg.norm(delta))
        if distance < 1e-9:
            return 0.0
        direction_home = delta / distance
        wind_multiplier = self._wind_multiplier(direction_home, wind_xy_mps)
        return (
            distance
            * self.base_wh_per_m
            * wind_multiplier
            * self.safety_factor
        )

    def step_energy_wh(
        self,
        velocity_xy_mps: NDArray[np.float64],
        wind_xy_mps: NDArray[np.float64],
        dt_s: float,
    ) -> float:
        if dt_s < 0:
            raise ValueError("dt_s must be non-negative")
        ground_speed = float(np.linalg.norm(velocity_xy_mps))
        if ground_speed < 1e-9 or dt_s == 0.0:
            return 0.0
        direction = velocity_xy_mps / ground_speed
        wind_multiplier = self._wind_multiplier(direction, wind_xy_mps)
        distance_m = ground_speed * dt_s
        return max(0.0, self.base_wh_per_m * distance_m * wind_multiplier)
