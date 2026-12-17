"""Deterministic battery model mismatch for controlled simulation experiments."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from risk_rth.models.battery import BatteryModel


@dataclass(frozen=True)
class BatteryTruth:
    """Actual capacity health and fixed SoC observation bias, not estimator noise."""

    health: float = 1.0
    soc_bias: float = 0.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.health) or not 0 < self.health <= 1:
            raise ValueError("actual battery health must be in (0, 1]")
        if not math.isfinite(self.soc_bias) or not -1 <= self.soc_bias <= 1:
            raise ValueError("SoC bias must be a finite fraction in [-1, 1]")

    def physical_model(self, nominal: BatteryModel) -> BatteryModel:
        return replace(nominal, health=self.health)

    def observe(self, actual_soc: float) -> float:
        if not math.isfinite(actual_soc) or not 0 <= actual_soc <= 1:
            raise ValueError("actual SoC must be in [0, 1]")
        return max(0.0, min(1.0, actual_soc + self.soc_bias))
