"""Causal scalar energy correction from completed interval measurements."""

from __future__ import annotations

import math
from dataclasses import replace

from risk_rth.models.energy import EnergyModel


class AdaptiveEnergyObserver:
    """Exponentially weighted energy ratio, not a calibrated uncertainty bound.

    Supply nominal (uncorrected) predicted energy and measured energy for
    the same completed interval. Use the resulting model only for future
    forecasts. Capacity and wind errors are not separately identifiable here.
    """

    def __init__(
        self,
        nominal: EnergyModel,
        alpha: float = 0.2,
        min_energy_wh: float = 0.01,
        min_scale: float = 0.5,
        max_scale: float = 3.0,
    ) -> None:
        if not all(
            math.isfinite(v) for v in (alpha, min_energy_wh, min_scale, max_scale)
        ):
            raise ValueError("observer parameters must be finite")
        if not 0 < alpha <= 1 or min_energy_wh <= 0:
            raise ValueError("invalid smoothing or energy threshold")
        if not 0 < min_scale <= 1 <= max_scale:
            raise ValueError("scale bounds must contain one")
        self.nominal = nominal
        self.alpha = alpha
        self.min_energy_wh = min_energy_wh
        self.min_scale = min_scale
        self.max_scale = max_scale
        self.scale = 1.0
        self.n_updates = 0

    @property
    def energy(self) -> EnergyModel:
        return replace(
            self.nominal, base_wh_per_m=self.nominal.base_wh_per_m * self.scale
        )

    def update(self, predicted_wh: float, measured_wh: float) -> bool:
        """Return whether a completed interval was accepted for adaptation."""
        if not all(math.isfinite(v) and v >= 0 for v in (predicted_wh, measured_wh)):
            raise ValueError("interval energies must be finite and nonnegative")
        if predicted_wh < self.min_energy_wh:
            return False
        ratio = measured_wh / predicted_wh
        ratio = min(self.max_scale, max(self.min_scale, ratio))
        self.scale += self.alpha * (ratio - self.scale)
        self.n_updates += 1
        return True
