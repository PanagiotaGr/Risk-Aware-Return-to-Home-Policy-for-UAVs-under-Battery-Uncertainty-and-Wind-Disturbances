import hashlib

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.simulation.frozen_wind import FrozenWind
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig


class ContinuePolicy:
    name = "test"

    def __init__(self, draws):
        self.draws = draws

    def should_return(self, position, home, soc, battery, wind, energy, rng, time_s):
        rng.random(self.draws)
        return False, None


def test_frozen_wind_independent_of_policy_rng(tmp_path):
    cfg = SimulatorConfig(max_time_s=20.0, target_xy_m=(1000.0, 0.0))
    wind = WindModel(std_mps=1.5)
    truth = FrozenWind.generate(wind, 1.0, 20, 7)
    assert truth == FrozenWind.generate(wind, 1.0, 20, 7)
    assert truth != FrozenWind.generate(wind, 1.0, 20, 8)
    path = truth.save(tmp_path)
    assert hashlib.sha256(path.read_bytes()).hexdigest() == truth.sha256
    for draws in (1, 200):
        simulator = MissionSimulator2D(
            cfg, BatteryModel(), wind, EnergyModel(), seed=7, frozen_wind=truth
        )
        result = simulator.run(ContinuePolicy(draws))
        assert simulator.consumed_wind_steps == list(range(20))
        observed = [(row["wind_x_mps"], row["wind_y_mps"]) for row in result.history]
        np.testing.assert_array_equal(observed, truth.samples)
