"""Time-indexed direct-route energy forecasts for synthetic 2D research."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator, RiskEstimate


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


@dataclass(frozen=True)
class StepEnergyRiskEstimator(MonteCarloRiskEstimator):
    """Use one battery draw and time-indexed wind path per Monte Carlo replicate.

    All destinations share wind prefixes and battery samples. The model assumes
    spatially uniform, independent temporal residuals and fixed ground speed.
    It does not certify obstacle avoidance or physical flight feasibility.
    """

    dt_s: float = 1.0
    speed_mps: float = 8.0
    max_route_steps: int = 10000

    def __post_init__(self) -> None:
        super().__post_init__()
        if (
            not np.isfinite(self.dt_s)
            or not np.isfinite(self.speed_mps)
            or self.dt_s <= 0
            or self.speed_mps <= 0
            or self.max_route_steps <= 0
        ):
            raise ValueError("invalid step-energy forecast grid")

    def estimate(
        self,
        position: NDArray[np.float64],
        home: NDArray[np.float64],
        estimated_soc: float,
        battery: BatteryModel,
        wind: WindModel,
        energy: EnergyModel,
        rng: np.random.Generator,
        time_s: float = 0.0,
    ) -> RiskEstimate:
        return self.estimate_destinations(
            position, {"home": home}, estimated_soc, battery, wind, energy, rng, time_s
        )["home"]

    def estimate_destinations(
        self,
        position: NDArray[np.float64],
        destinations: dict[str, NDArray[np.float64]],
        estimated_soc: float,
        battery: BatteryModel,
        wind: WindModel,
        energy: EnergyModel,
        rng: np.random.Generator,
        time_s: float = 0.0,
    ) -> dict[str, RiskEstimate]:
        if not destinations:
            raise ValueError("at least one destination is required")
        routes = {}
        for name, destination in destinations.items():
            distance = np.linalg.norm(np.asarray(destination) - np.asarray(position))
            if distance > self.max_route_steps * self.speed_mps * self.dt_s:
                raise ValueError("route exceeds forecast step limit")
            case = ReturnCase(
                tuple(position),
                tuple(destination),
                estimated_soc,
                time_s,
                self.dt_s,
                self.speed_mps,
            )
            routes[name] = case.velocities()
        steps = max(map(len, routes.values()))
        means = np.asarray(
            [wind.deterministic(time_s + i * self.dt_s) for i in range(steps)]
        ).reshape(steps, 2)
        winds = rng.normal(means, wind.std_mps, size=(self.n_samples, steps, 2))
        available = battery.sample_available_energy_wh(estimated_soc, self.n_samples, rng)
        return {
            name: self.assess_energy_samples(
                route_energy(velocities, winds[:, : len(velocities)], self.dt_s, energy),
                available,
            )
            for name, velocities in routes.items()
        }
