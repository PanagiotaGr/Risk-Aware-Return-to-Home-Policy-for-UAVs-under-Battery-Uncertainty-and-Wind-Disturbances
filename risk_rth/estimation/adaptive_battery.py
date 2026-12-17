"""Causal capacity identification from synthetic discharge measurements."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from risk_rth.models.battery import BatteryModel


class AdaptiveBatteryObserver:
    """Identify constant effective capacity and SoC offset within a discharge.

    Requires an independent preflight SoC anchor and cumulative energy meter.
    Clipped observations cannot be used in the linear regression. This is
    point identification under a simplified model, not a calibrated posterior.
    """

    def __init__(
        self, nominal: BatteryModel, anchor_soc: float, min_span_wh: float = 1.0
    ) -> None:
        if not math.isfinite(anchor_soc) or not 0 <= anchor_soc <= 1:
            raise ValueError("anchor SoC must be a finite fraction")
        if not math.isfinite(min_span_wh) or min_span_wh <= 0:
            raise ValueError("minimum energy span must be positive")
        if nominal.health <= 0:
            raise ValueError("nominal health must be positive")
        self.nominal = nominal
        self.anchor_soc = anchor_soc
        self.min_span_wh = min_span_wh
        self.health = nominal.health
        self.bias = 0.0
        self.soc = anchor_soc
        self.ready = False
        self._last_energy = -1.0
        self._samples: list[tuple[float, float]] = []

    @property
    def battery(self) -> BatteryModel:
        # Keep the original Monte Carlo SoC uncertainty; do not claim a tighter
        # posterior or silently treat health identification as calibrated.
        return replace(self.nominal, health=self.health)

    def update(self, observed_soc: float, cumulative_wh: float) -> None:
        if not math.isfinite(observed_soc) or not 0 <= observed_soc <= 1:
            raise ValueError("observed SoC must be a finite fraction")
        if (
            not math.isfinite(cumulative_wh)
            or cumulative_wh < 0
            or cumulative_wh <= self._last_energy
        ):
            raise ValueError("energy meter must be finite and strictly increasing")
        self._last_energy = cumulative_wh
        if 0 < observed_soc < 1:
            self._samples.append((cumulative_wh, observed_soc))
        if (
            len(self._samples) >= 2
            and self._samples[-1][0] - self._samples[0][0] >= self.min_span_wh
        ):
            energy, obs = np.asarray(self._samples).T
            centered = energy - energy.mean()
            slope = float(centered @ (obs - obs.mean()) / (centered @ centered))
            if slope < 0:
                health = -1 / (self.nominal.capacity_wh * slope)
                # Out-of-model estimates leave the last valid fit unchanged.
                if 0.1 <= health <= 1.000001:
                    self.health = min(1.0, health)
                    self.bias = float(obs.mean() - slope * energy.mean() - self.anchor_soc)
                    self.ready = True
        self.soc = float(
            np.clip(
                self.anchor_soc - cumulative_wh / (self.nominal.capacity_wh * self.health),
                0,
                1,
            )
        )
