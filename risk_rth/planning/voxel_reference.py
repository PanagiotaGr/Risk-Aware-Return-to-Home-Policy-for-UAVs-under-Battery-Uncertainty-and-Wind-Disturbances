"""Bounded, known-free voxel planning for simulation research only.

The graph contains explicitly free voxels; unknown is never assumed free.
Six-connected steps avoid diagonal corner cutting. This is a geometric
reference planner, not a dynamically feasible flight controller.
"""

from __future__ import annotations

from collections import Counter
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import product
from math import isfinite

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator, RiskEstimate

Voxel = tuple[int, int, int]
STEPS = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))


@dataclass(frozen=True)
class VoxelMap:
    free: frozenset[Voxel]
    resolution_m: float = 1.0

    def __post_init__(self):
        if not isfinite(self.resolution_m) or self.resolution_m <= 0:
            raise ValueError("resolution must be finite and positive")

    def with_clearance(self, cells: int) -> VoxelMap:
        """Conservative Chebyshev erosion of known free space."""
        if not isinstance(cells, int) or cells < 0:
            raise ValueError("clearance must be a nonnegative integer")
        if not cells:
            return self
        offsets = tuple(product(range(-cells, cells + 1), repeat=3))
        return VoxelMap(
            frozenset(
                p
                for p in self.free
                if all(tuple(a + b for a, b in zip(p, d)) in self.free for d in offsets)
            ),
            self.resolution_m,
        )

    def points(self, route: Iterable[Voxel]) -> np.ndarray:
        """Voxel centres in the synthetic east/north/up frame."""
        return (np.asarray(tuple(route), dtype=float) + 0.5) * self.resolution_m


def astar(
    grid: VoxelMap,
    start: Voxel,
    goal: Voxel,
    edge_cost: Callable[[Voxel, Voxel], float] | None = None,
    minimum_step_cost: float = 0.0,
) -> tuple[Voxel, ...] | None:
    """Find a minimum-cost graph route, or None when no known-free route exists.

    Custom costs must be finite and at least minimum_step_cost. The default
    zero heuristic for custom costs is Dijkstra and requires no cost guess.
    """
    if not isfinite(minimum_step_cost) or minimum_step_cost < 0:
        raise ValueError("invalid heuristic bound")
    if start not in grid.free or goal not in grid.free:
        return None
    if edge_cost is None:
        edge_cost = lambda a, b: grid.resolution_m  # noqa: E731
        minimum_step_cost = grid.resolution_m

    def h(p):
        return minimum_step_cost * sum(abs(a - b) for a, b in zip(p, goal))

    queue = [(h(start), 0.0, start)]
    distance = {start: 0.0}
    predecessor = {}
    while queue:
        _, current_cost, current = heappop(queue)
        if current_cost != distance[current]:
            continue
        if current == goal:
            route = [current]
            while route[-1] != start:
                route.append(predecessor[route[-1]])
            return tuple(reversed(route))
        for step in STEPS:
            neighbor = tuple(a + b for a, b in zip(current, step))
            if neighbor not in grid.free:
                continue
            cost = float(edge_cost(current, neighbor))
            if not isfinite(cost) or cost < minimum_step_cost or cost <= 0:
                raise ValueError("invalid edge cost")
            candidate = current_cost + cost
            if candidate < distance.get(neighbor, float("inf")):
                distance[neighbor] = candidate
                predecessor[neighbor] = current
                heappush(queue, (candidate + h(neighbor), candidate, neighbor))
    return None


@dataclass(frozen=True)
class RouteAssessment:
    name: str
    voxels: tuple[Voxel, ...]
    length_m: float
    mean_energy_wh: float
    risk: RiskEstimate


def segment_energy(
    start: np.ndarray,
    end: np.ndarray,
    wind_ne: np.ndarray,
    energy: EnergyModel,
    vertical_wh_per_m: float,
) -> float:
    """Reuse horizontal research model with an explicit vertical-cost assumption."""
    if not isfinite(vertical_wh_per_m) or vertical_wh_per_m <= 0:
        raise ValueError("vertical cost must be finite and positive")
    # Synthetic map is ENU; research energy model uses North/East.
    return energy.required_energy_wh(start[[1, 0]], end[[1, 0]], wind_ne) + (
        abs(end[2] - start[2]) * vertical_wh_per_m
    )


def _assess_sampled_route(
    name: str,
    grid: VoxelMap,
    route: tuple[Voxel, ...],
    winds: np.ndarray,
    available: np.ndarray,
    energy: EnergyModel,
    vertical_wh_per_m: float,
    estimator: MonteCarloRiskEstimator,
    extra_reserve_wh: float,
) -> RouteAssessment:
    """Sum per-direction costs using identical wind samples for all edges."""
    steps = Counter(tuple(b - a for a, b in zip(p, q)) for p, q in zip(route, route[1:]))
    if not route or any(p not in grid.free for p in route) or any(d not in STEPS for d in steps):
        raise ValueError("invalid known-free voxel route")
    required = np.full(estimator.n_samples, extra_reserve_wh, dtype=float)
    zero = np.zeros(3)
    for step, count in steps.items():
        end = np.asarray(step, dtype=float) * grid.resolution_m
        required += count * np.array(
            [segment_energy(zero, end, w, energy, vertical_wh_per_m) for w in winds]
        )
    return RouteAssessment(
        name,
        route,
        (len(route) - 1) * grid.resolution_m,
        float(required.mean() - extra_reserve_wh),
        estimator.assess_energy_samples(required, available),
    )


def assess_fixed_route(
    grid: VoxelMap,
    route: tuple[Voxel, ...],
    *,
    soc: float,
    battery: BatteryModel,
    wind: WindModel,
    energy: EnergyModel,
    vertical_wh_per_m: float,
    seed: int,
    samples: int = 512,
    extra_reserve_wh: float = 0.0,
) -> RouteAssessment:
    """Re-evaluate an existing connected route with updated energy beliefs."""
    if not isfinite(soc) or not 0 <= soc <= 1:
        raise ValueError("invalid state of charge")
    if not isfinite(extra_reserve_wh) or extra_reserve_wh < 0:
        raise ValueError("invalid extra reserve")
    if not isfinite(vertical_wh_per_m) or vertical_wh_per_m <= 0:
        raise ValueError("invalid vertical cost")
    rng = np.random.default_rng(seed)
    winds = wind.sample(samples, rng)
    available = battery.sample_available_energy_wh(soc, samples, rng)
    return _assess_sampled_route(
        "remaining",
        grid,
        route,
        winds,
        available,
        energy,
        vertical_wh_per_m,
        MonteCarloRiskEstimator(n_samples=samples),
        extra_reserve_wh,
    )


def compare_routes(
    grid: VoxelMap,
    start: Voxel,
    goal: Voxel,
    *,
    soc: float,
    battery: BatteryModel,
    wind: WindModel,
    energy: EnergyModel,
    vertical_wh_per_m: float,
    seed: int,
    samples: int = 512,
    extra_reserve_wh: float = 0.0,
) -> list[RouteAssessment]:
    """Compare distance and expected-energy graph objectives on the same samples."""
    if not isfinite(soc) or not 0 <= soc <= 1:
        raise ValueError("invalid state of charge")
    if not isfinite(extra_reserve_wh) or extra_reserve_wh < 0:
        raise ValueError("invalid extra reserve")
    if not isfinite(vertical_wh_per_m) or vertical_wh_per_m <= 0:
        raise ValueError("invalid vertical cost")
    mean_wind = wind.deterministic()

    costs = {
        step: segment_energy(
            np.zeros(3), np.asarray(step) * grid.resolution_m, mean_wind, energy, vertical_wh_per_m
        )
        for step in STEPS
    }

    def cost(a, b):
        return costs[tuple(q - p for p, q in zip(a, b))]

    candidates = {
        "shortest": astar(grid, start, goal),
        "mean_energy": astar(grid, start, goal, cost, min(costs.values())),
    }
    rng = np.random.default_rng(seed)
    winds = wind.sample(samples, rng)
    available = battery.sample_available_energy_wh(soc, samples, rng)
    estimator = MonteCarloRiskEstimator(n_samples=samples)
    assessments = []
    for name, route in candidates.items():
        if route is None:
            continue
        assessments.append(
            _assess_sampled_route(
                name,
                grid,
                route,
                winds,
                available,
                energy,
                vertical_wh_per_m,
                estimator,
                extra_reserve_wh,
            )
        )
    return assessments


def select_route(
    assessments: Iterable[RouteAssessment], threshold: float = 0.95
) -> RouteAssessment | None:
    """Reject every candidate below the finite-sample confidence threshold."""
    if not 0 <= threshold <= 1:
        raise ValueError("threshold must lie in [0, 1]")
    return min(
        (route for route in assessments if route.risk.ci_low >= threshold),
        key=lambda route: (route.mean_energy_wh, -route.risk.ci_low),
        default=None,
    )
