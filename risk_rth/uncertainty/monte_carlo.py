"""Monte Carlo safe-return probability estimator."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel


@dataclass(frozen=True)
class RiskEstimate:
    """Safe-return probability estimate with a binomial confidence interval."""

    p_safe: float
    ci_low: float
    ci_high: float
    n_samples: int
    required_energy_samples_wh: NDArray[np.float64]


@dataclass(frozen=True)
class MonteCarloRiskEstimator:
    """Estimate P(E_required <= E_available | belief state) by Monte Carlo sampling.

    The confidence interval quantifies finite-sample uncertainty in the estimated
    Bernoulli success probability. It does not account for structural model error
    in the battery, wind, or energy models.
    """

    n_samples: int = 512
    confidence_z: float = 1.96

    def __post_init__(self) -> None:
        if self.n_samples <= 0:
            raise ValueError("n_samples must be positive")
        if self.confidence_z <= 0:
            raise ValueError("confidence_z must be positive")

    def _risk_estimate(
        self,
        required: NDArray[np.float64],
        available: NDArray[np.float64],
    ) -> RiskEstimate:
        if required.shape != available.shape:
            raise ValueError("required and available energy samples must have identical shapes")
        if required.size != self.n_samples:
            raise ValueError("sample arrays must contain n_samples entries")

        safe = required <= available
        p_safe = float(np.mean(safe))

        # Wilson score interval is well behaved for finite Bernoulli samples,
        # including the important edge cases p_hat = 0 and p_hat = 1.
        n = float(self.n_samples)
        z2 = self.confidence_z**2
        denominator = 1.0 + z2 / n
        centre = (p_safe + z2 / (2.0 * n)) / denominator
        half_width = (
            self.confidence_z
            * np.sqrt(p_safe * (1.0 - p_safe) / n + z2 / (4.0 * n**2))
            / denominator
        )

        return RiskEstimate(
            p_safe=p_safe,
            ci_low=max(0.0, float(centre - half_width)),
            ci_high=min(1.0, float(centre + half_width)),
            n_samples=self.n_samples,
            required_energy_samples_wh=required,
        )

    def assess_energy_samples(
        self,
        required: NDArray[np.float64],
        available: NDArray[np.float64],
    ) -> RiskEstimate:
        """Assess externally calculated route-energy samples with the same interval."""
        required = np.asarray(required, dtype=float)
        available = np.asarray(available, dtype=float)
        if required.ndim != 1 or available.ndim != 1:
            raise ValueError("energy samples must be one-dimensional")
        if not np.all(np.isfinite(required)) or not np.all(np.isfinite(available)):
            raise ValueError("energy samples must be finite")
        if np.any(required < 0) or np.any(available < 0):
            raise ValueError("energy samples must be nonnegative")
        return self._risk_estimate(required, available)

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
        wind_samples = wind.sample(self.n_samples, rng, time_s=time_s)
        available = battery.sample_available_energy_wh(estimated_soc, self.n_samples, rng)
        required = np.array(
            [energy.required_energy_wh(position, home, w) for w in wind_samples], dtype=float
        )
        return self._risk_estimate(required, available)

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
        """Evaluate destinations with common random numbers for fair comparison.

        Each destination sees the same sampled wind realization and the same
        sampled available battery energy. This reduces comparison noise and
        preserves dependence induced by a shared uncertain mission state.
        """

        if not destinations:
            raise ValueError("at least one destination is required")
        wind_samples = wind.sample(self.n_samples, rng, time_s=time_s)
        available = battery.sample_available_energy_wh(estimated_soc, self.n_samples, rng)
        estimates: dict[str, RiskEstimate] = {}
        for name, destination in destinations.items():
            required = np.array(
                [energy.required_energy_wh(position, destination, w) for w in wind_samples],
                dtype=float,
            )
            estimates[name] = self._risk_estimate(required, available)
        return estimates
