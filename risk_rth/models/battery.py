"""Battery state-of-charge and uncertainty models.

The model is deliberately simple and documented as simulation-only. It is not a
validated electrochemical battery model.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class BatteryModel:
    """Nominal SoC model with Gaussian estimator uncertainty."""

    capacity_wh: float = 100.0
    soc_noise_std: float = 0.03
    health: float = 1.0
    reserve_soc: float = 0.08

    def __post_init__(self) -> None:
        if self.capacity_wh <= 0:
            raise ValueError("capacity_wh must be positive")
        if self.soc_noise_std < 0:
            raise ValueError("soc_noise_std must be non-negative")
        if not 0.0 <= self.health <= 1.0:
            raise ValueError("health must lie in [0, 1]")
        if not 0.0 <= self.reserve_soc < 1.0:
            raise ValueError("reserve_soc must lie in [0, 1)")

    def available_energy_wh(self, soc: float) -> float:
        """Return usable energy after preserving a safety reserve."""
        usable_soc = max(0.0, min(1.0, soc) - self.reserve_soc)
        return usable_soc * self.capacity_wh * self.health

    def sample_available_energy_wh(
        self, estimated_soc: float, n: int, rng: np.random.Generator
    ) -> np.ndarray:
        """Sample available energy from uncertain SoC estimates."""
        if n <= 0:
            raise ValueError("n must be positive")
        soc_samples = rng.normal(estimated_soc, self.soc_noise_std, size=n)
        soc_samples = np.clip(soc_samples, 0.0, 1.0)
        usable_soc = np.maximum(0.0, soc_samples - self.reserve_soc)
        return usable_soc * self.capacity_wh * self.health

    def drain_soc(self, soc: float, energy_used_wh: float) -> float:
        """Apply energy drain to SoC."""
        if energy_used_wh < 0:
            raise ValueError("energy_used_wh must be non-negative")
        effective_capacity = self.capacity_wh * max(self.health, 1e-6)
        return max(0.0, min(1.0, soc) - energy_used_wh / effective_capacity)
