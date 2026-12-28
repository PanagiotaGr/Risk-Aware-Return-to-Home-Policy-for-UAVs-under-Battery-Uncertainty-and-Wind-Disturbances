"""Experimental plug-in risk forecasts using causal observer states."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from risk_rth.estimation.adaptive_battery import AdaptiveBatteryObserver
from risk_rth.estimation.adaptive_energy import AdaptiveEnergyObserver
from risk_rth.estimation.adaptive_wind import AdaptiveWindObserver
from risk_rth.uncertainty.monte_carlo import RiskEstimate
from risk_rth.uncertainty.step_energy import StepEnergyRiskEstimator


@dataclass
class AdaptiveRiskEstimator:
    """Combine observer point estimates without claiming posterior calibration.

    The caller must supply only completed-interval observations before a
    forecast. Energy updates must use unscaled nominal predictions conditioned
    on observed wind, not predictions already corrected by the energy observer.
    This adapter does not synchronize telemetry or enforce observation freshness.
    """

    battery: AdaptiveBatteryObserver
    wind: AdaptiveWindObserver
    energy: AdaptiveEnergyObserver
    estimator: StepEnergyRiskEstimator

    def estimate(
        self,
        position: NDArray[np.float64],
        home: NDArray[np.float64],
        observed_soc: float,
        rng: np.random.Generator,
        time_s: float = 0.0,
    ) -> RiskEstimate:
        soc = self.battery.soc if self.battery.ready else observed_soc
        return self.estimator.estimate(
            position,
            home,
            soc,
            self.battery.battery,
            self.wind.wind,
            self.energy.energy,
            rng,
            time_s,
        )
