"""Online horizontal wind bias estimation from synchronized velocity vectors."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from risk_rth.models.wind import WindModel


class AdaptiveWindObserver:
    """Estimate additive wind bias, retaining nominal gust and noise assumptions.

    Both velocity vectors must use the same inertial frame and timestamp.
    Air-relative velocity must be independently measured or estimated.
    This observer does not produce a calibrated uncertainty posterior.
    """

    def __init__(self, nominal: WindModel, beta: float = 0.2) -> None:
        if not math.isfinite(beta) or not 0 < beta <= 1:
            raise ValueError("beta must be in (0, 1]")
        self.nominal = nominal
        self.beta = beta
        self.bias = np.zeros(2)
        self.n_updates = 0
        self._last_time = -math.inf

    @property
    def wind(self) -> WindModel:
        mean = np.asarray(self.nominal.mean_xy_mps) + self.bias
        return replace(self.nominal, mean_xy_mps=(float(mean[0]), float(mean[1])))

    def update(
        self,
        ground_xy_mps: tuple[float, float],
        air_xy_mps: tuple[float, float],
        time_s: float,
    ) -> None:
        ground = np.asarray(ground_xy_mps, dtype=float)
        air = np.asarray(air_xy_mps, dtype=float)
        if ground.shape != (2,) or air.shape != (2,):
            raise ValueError("expected horizontal velocity vectors")
        if not np.isfinite(ground).all() or not np.isfinite(air).all():
            raise ValueError("velocities must be finite")
        if not math.isfinite(time_s) or time_s < 0 or time_s <= self._last_time:
            raise ValueError("timestamps must be nonnegative and strictly increasing")
        residual = ground - air - self.nominal.deterministic(time_s)
        if not np.isfinite(residual).all():
            raise ValueError("wind residual must be finite")
        self.bias = (1 - self.beta) * self.bias + self.beta * residual
        self._last_time = time_s
        self.n_updates += 1
