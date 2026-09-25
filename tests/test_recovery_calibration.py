from __future__ import annotations

import numpy as np

from risk_rth.evaluation.recovery_calibration import simulate_direct_recovery
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel


def test_direct_recovery_preserves_reserve_in_easy_case() -> None:
    outcome = simulate_direct_recovery(
        position_xy_m=np.array([40.0, 0.0]),
        destination_xy_m=np.array([0.0, 0.0]),
        initial_soc=0.8,
        battery=BatteryModel(
            capacity_wh=100.0,
            soc_noise_std=0.0,
            reserve_soc=0.1,
        ),
        wind=WindModel(std_mps=0.0),
        energy=EnergyModel(
            base_wh_per_m=0.001,
            safety_factor=1.0,
        ),
        rng=np.random.default_rng(1),
        ground_speed_mps=8.0,
    )

    assert outcome.safe_arrival
    assert outcome.final_soc >= 0.1


def test_direct_recovery_marks_reserve_violation_unsafe() -> None:
    outcome = simulate_direct_recovery(
        position_xy_m=np.array([500.0, 0.0]),
        destination_xy_m=np.array([0.0, 0.0]),
        initial_soc=0.15,
        battery=BatteryModel(
            capacity_wh=10.0,
            soc_noise_std=0.0,
            reserve_soc=0.1,
        ),
        wind=WindModel(std_mps=0.0),
        energy=EnergyModel(
            base_wh_per_m=0.01,
            safety_factor=1.0,
        ),
        rng=np.random.default_rng(2),
        ground_speed_mps=8.0,
    )

    assert not outcome.safe_arrival
    assert outcome.final_soc < 0.1
