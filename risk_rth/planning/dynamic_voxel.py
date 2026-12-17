"""Snapshot-based 3D replanning in a synthetic known-free voxel graph."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from math import isfinite

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.planning.route_tracking import route_valid
from risk_rth.planning.voxel_reference import (
    RouteAssessment,
    Voxel,
    VoxelMap,
    astar,
    segment_energy,
)
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


@dataclass(frozen=True)
class ReplanResult:
    status: str
    selected: RouteAssessment | None
    candidates: tuple[RouteAssessment, ...]


def replan(
    grid: VoxelMap,
    current: Voxel,
    goal: Voxel,
    wind_ne_by_cell: Mapping[Voxel, tuple[float, float]],
    *,
    soc: float,
    battery: BatteryModel,
    energy: EnergyModel,
    previous_route: tuple[Voxel, ...] = (),
    wind_std_mps: float = 0.5,
    vertical_wh_per_m: float = 0.06,
    extra_reserve_wh: float = 0.0,
    threshold: float = 0.95,
    samples: int = 128,
    seed: int = 7,
    clearance_cells: int = 0,
) -> ReplanResult:
    """Replan from the current cell, with fresh map and energy information.

    The wind field is frozen for this planning snapshot, not for the mission.
    A shared Gaussian offset represents uncertain wind bias across the graph.
    No unknown cells or cells without wind coverage are admitted. Candidate
    search is limited to shortest, nominal-energy and remaining prior routes.
    """
    if (
        not 0 <= soc <= 1
        or not 0 <= threshold <= 1
        or not isfinite(wind_std_mps)
        or wind_std_mps < 0
        or not isfinite(vertical_wh_per_m)
        or vertical_wh_per_m <= 0
        or not isfinite(extra_reserve_wh)
        or extra_reserve_wh < 0
    ):
        raise ValueError("invalid planning belief")
    estimator = MonteCarloRiskEstimator(n_samples=samples)
    safe = grid.with_clearance(clearance_cells)
    field = {}
    for cell in safe.free:
        if cell in wind_ne_by_cell:
            vector = np.asarray(wind_ne_by_cell[cell], dtype=float)
            if vector.shape != (2,) or not np.all(np.isfinite(vector)):
                raise ValueError("invalid cell wind")
            field[cell] = vector
    safe = VoxelMap(frozenset(field), grid.resolution_m)

    def nominal(a, b):
        start, end = safe.points((a, b))
        return segment_energy(start, end, (field[a] + field[b]) / 2, energy, vertical_wh_per_m)

    routes = {
        "shortest": astar(safe, current, goal),
        "spatial_energy": astar(safe, current, goal, nominal),
    }
    if current in previous_route:
        remaining = previous_route[previous_route.index(current) :]
        if remaining[-1] == goal and route_valid(remaining, safe.free):
            routes["previous"] = remaining

    rng = np.random.default_rng(seed)
    bias = rng.normal(0.0, wind_std_mps, size=(samples, 2))
    available = battery.sample_available_energy_wh(soc, samples, rng)
    assessed = []
    for name, route in routes.items():
        if route is None:
            continue
        required = np.full(samples, extra_reserve_wh, dtype=float)
        for a, b in zip(route, route[1:]):
            start, end = safe.points((a, b))
            mean = (field[a] + field[b]) / 2
            required += np.array(
                [
                    segment_energy(start, end, mean + offset, energy, vertical_wh_per_m)
                    for offset in bias
                ]
            )
        assessed.append(
            RouteAssessment(
                name,
                route,
                (len(route) - 1) * safe.resolution_m,
                float(required.mean() - extra_reserve_wh),
                estimator.assess_energy_samples(required, available),
            )
        )

    selected = min(
        (item for item in assessed if item.risk.ci_low >= threshold),
        key=lambda item: (item.mean_energy_wh, -item.risk.ci_low, item.voxels),
        default=None,
    )
    if selected is None:
        status = "energy_infeasible" if assessed else "no_known_route"
    elif current == goal:
        status = "arrived"
    else:
        status = "route_available"
    return ReplanResult(status, selected, tuple(assessed))
