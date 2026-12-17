"""Immutable time-indexed exogenous wind for paired simulation experiments."""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from risk_rth.models.wind import WindModel


@dataclass(frozen=True)
class FrozenWind:
    dt_s: float
    samples: tuple[tuple[float, float], ...]

    def __post_init__(self):
        if not np.isfinite(self.dt_s) or self.dt_s <= 0 or not self.samples:
            raise ValueError("positive time step and nonempty samples required")
        data = np.asarray(self.samples, dtype=float)
        if data.shape != (len(self.samples), 2) or not np.all(np.isfinite(data)):
            raise ValueError("wind samples must be finite XY pairs")

    @classmethod
    def generate(cls, wind: WindModel, dt_s: float, steps: int, seed: int) -> FrozenWind:
        if steps <= 0:
            raise ValueError("positive number of steps required")
        rng = np.random.default_rng(np.random.SeedSequence([seed, 9137]))
        samples = []
        for step in range(steps):
            sample = rng.normal(wind.deterministic(step * dt_s), wind.std_mps, size=2)
            samples.append((float(sample[0]), float(sample[1])))
        return cls(dt_s, tuple(samples))

    @classmethod
    def correlated(
        cls, wind: WindModel, dt_s: float, steps: int, seed: int, correlation_time_s: float
    ) -> FrozenWind:
        """Stationary Gaussian AR(1) residuals with exponential time correlation."""
        if (
            steps <= 0
            or not np.isfinite(dt_s)
            or dt_s <= 0
            or not np.isfinite(correlation_time_s)
            or correlation_time_s <= 0
        ):
            raise ValueError("positive finite time grid and correlation time required")
        rng = np.random.default_rng(np.random.SeedSequence([seed, 9138]))
        rho = np.exp(-dt_s / correlation_time_s)
        innovation_std = wind.std_mps * np.sqrt(-np.expm1(-2 * dt_s / correlation_time_s))
        residual = rng.normal(0.0, wind.std_mps, size=2)
        samples = []
        for step in range(steps):
            sample = wind.deterministic(step * dt_s) + residual
            samples.append((float(sample[0]), float(sample[1])))
            residual = rho * residual + rng.normal(0.0, innovation_std, size=2)
        return cls(dt_s, tuple(samples))

    def payload(self) -> bytes:
        return json.dumps(
            {"dt_s": self.dt_s, "wind_xy_mps": self.samples},
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
        ).encode("utf-8")

    @property
    def sha256(self) -> str:
        return hashlib.sha256(self.payload()).hexdigest()

    def save(self, directory: Path) -> Path:
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / (self.sha256 + ".json")
        path.write_bytes(self.payload())
        return path
