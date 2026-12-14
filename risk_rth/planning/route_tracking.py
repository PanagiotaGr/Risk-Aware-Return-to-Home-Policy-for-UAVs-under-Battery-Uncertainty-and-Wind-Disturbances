"""Simulation-only voxel route tracking and explicit gravity-aligned frame conversion."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, floor, isfinite, sin
from typing import Iterable

import numpy as np

Cell = tuple[int, int, int]


def xyz(values: Iterable[float]) -> np.ndarray:
    point = np.asarray(tuple(values), dtype=float)
    if point.shape != (3,) or not np.all(np.isfinite(point)):
        raise ValueError("expected a finite three-dimensional point")
    return point


@dataclass(frozen=True)
class MapToNed:
    """Gravity-aligned map to PX4 local NED; no implicit calibration."""

    yaw_rad: float
    origin_ned: tuple[float, float, float]

    def __post_init__(self):
        if not isfinite(self.yaw_rad):
            raise ValueError("yaw must be finite")
        xyz(self.origin_ned)

    def to_ned(self, point: Iterable[float]) -> np.ndarray:
        x, y, z = xyz(point)
        c, s = cos(self.yaw_rad), sin(self.yaw_rad)
        return xyz(self.origin_ned) + np.array([s * x + c * y, c * x - s * y, -z])

    def to_map(self, point: Iterable[float]) -> np.ndarray:
        n, e, d = xyz(point) - xyz(self.origin_ned)
        c, s = cos(self.yaw_rad), sin(self.yaw_rad)
        return np.array([c * e + s * n, -s * e + c * n, -d])

    def wind_to_map_ne(self, north: float, east: float) -> tuple[float, float]:
        x, y, _ = self.to_map(xyz(self.origin_ned) + xyz((north, east, 0)))
        return float(y), float(x)


def cell_at(point: Iterable[float], resolution: float) -> Cell:
    if not isfinite(resolution) or resolution <= 0:
        raise ValueError("invalid voxel resolution")
    return tuple(floor(float(v) / resolution) for v in xyz(point))


def center(cell: Cell, resolution: float) -> np.ndarray:
    if not isfinite(resolution) or resolution <= 0:
        raise ValueError("invalid voxel resolution")
    return (xyz(cell) + 0.5) * resolution


def route_valid(route: tuple[Cell, ...], free: set[Cell] | frozenset[Cell]) -> bool:
    return (
        bool(route)
        and all(p in free for p in route)
        and all(sum(abs(a - b) for a, b in zip(p, q)) == 1 for p, q in zip(route, route[1:]))
    )


@dataclass(frozen=True)
class TrackingResult:
    state: str
    target: np.ndarray | None


class RouteTracker:
    """Latch one adjacent waypoint until it is reached; never skip unknown cells."""

    def __init__(self, resolution: float, tolerance: float):
        if (
            not isfinite(resolution)
            or not isfinite(tolerance)
            or not 0 < tolerance < resolution / 2
        ):
            raise ValueError("tolerance must be less than half a voxel")
        self.resolution = resolution
        self.tolerance = tolerance
        self.route: tuple[Cell, ...] = ()
        self.index = 0

    def reset(self) -> None:
        self.route = ()
        self.index = 0

    def load(self, route: tuple[Cell, ...], position: Iterable[float], free: set[Cell]) -> None:
        if not route_valid(route, free) or cell_at(position, self.resolution) != route[0]:
            raise ValueError("route is not connected, known-free and anchored at current cell")
        self.route = route
        self.index = 0

    def remaining(self) -> tuple[Cell, ...]:
        return self.route[max(0, self.index - 1) :]

    def step(self, position: Iterable[float], free: set[Cell]) -> TrackingResult:
        p = xyz(position)
        if not self.route or not route_valid(self.remaining(), free):
            self.reset()
            return TrackingResult("invalid_route", None)
        current = cell_at(p, self.resolution)
        if current not in self.route[max(0, self.index - 1) : self.index + 1]:
            self.reset()
            return TrackingResult("off_route", None)
        target = center(self.route[self.index], self.resolution)
        if np.linalg.norm(p - target) <= self.tolerance:
            if self.index == len(self.route) - 1:
                return TrackingResult("arrived", target)
            self.index += 1
            target = center(self.route[self.index], self.resolution)
        return TrackingResult("tracking", target)
