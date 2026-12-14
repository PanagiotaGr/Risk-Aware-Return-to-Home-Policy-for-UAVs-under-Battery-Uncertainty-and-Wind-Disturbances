import math

import numpy as np
import pytest

from risk_rth.models.battery import BatteryModel
from risk_rth.planning.belief_envelope import belief_supported, conservative_belief


def test_observed_sitl_battery_step_is_covered_by_assessed_floor():
    before = (0.7213830947875977, 0.03, 0.0, 0.0, 0.5)
    after = (0.7047185897827148, 0.03, 0.0, 0.0, 0.5)
    assessed = conservative_belief(before, 0.04)
    assert assessed[0] == pytest.approx(before[0] - 0.04)
    assert belief_supported(assessed, after)
    assert not belief_supported(assessed, (0.68, *after[1:]))
    assert not belief_supported(conservative_belief(before, 0.01), after)


def test_lower_soc_does_not_increase_sampled_available_energy():
    battery = BatteryModel(capacity_wh=100.0, soc_noise_std=0.03, reserve_soc=0.08)
    nominal = (0.72, 0.03, 0.0, 0.0, 0.5)
    assessed = conservative_belief(nominal, 0.04)
    lower = battery.sample_available_energy_wh(assessed[0], 512, np.random.default_rng(7))
    upper = battery.sample_available_energy_wh(nominal[0], 512, np.random.default_rng(7))
    assert np.all(lower <= upper)


def test_wind_and_uncertainty_consistency_checks_are_not_relaxed():
    assessed = conservative_belief((0.7, 0.03, 0.0, 0.0, 0.5), 0.04)
    assert not belief_supported(assessed, (0.7, 0.05, 0.0, 0.0, 0.5))
    assert not belief_supported(assessed, (0.7, 0.03, 0.6, 0.0, 0.5))
    assert not belief_supported(assessed, (0.7, 0.03, 0.0, 0.0, 0.8))
    assert not belief_supported(assessed, (math.nan, 0.03, 0.0, 0.0, 0.5))


def test_floor_is_bounded_and_invalid_margin_rejected():
    assert conservative_belief((0.02, 0.03, 0.0, 0.0, 0.5), 0.04)[0] == 0.0
    with pytest.raises(ValueError):
        conservative_belief((0.7, 0.03, 0.0, 0.0, 0.5), 0.2)
