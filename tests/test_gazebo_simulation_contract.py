"""Checks on the Gazebo and PX4 scenario files that need no ROS installation."""

from pathlib import Path

import numpy as np
import pytest
import yaml

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.sequential_policy import SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator

ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = ROOT / "src/uav_gazebo/config/scenarios"
PX4_CONFIGS = ROOT / "src/uav_bringup/config"


def first_recovery(planner, capacity_wh, soc_std, wind, wind_std):
    """Fly straight out at a fixed SoC and return the first recovery action."""
    energy = EnergyModel(
        base_wh_per_m=planner["energy.base_wh_per_m"],
        airspeed_mps=planner["energy.airspeed_mps"],
        headwind_gain=planner["energy.headwind_gain"],
        crosswind_gain=planner["energy.crosswind_gain"],
        safety_factor=planner["energy.safety_factor"],
    )
    battery = BatteryModel(
        capacity_wh=capacity_wh, soc_noise_std=soc_std, reserve_soc=planner["battery.reserve_soc"]
    )
    threshold = planner["safe_return_threshold"]
    supervisor = RiskAwareMissionSupervisor(
        RiskAwareDestinationSelector(threshold, MonteCarloRiskEstimator(planner["mc_samples"])),
        SequentialRiskPolicy(threshold, planner["minimum_reserve_wh"]),
    )
    rng = np.random.default_rng(7)
    for distance in np.arange(0.0, 3000.0, 5.0):
        action = supervisor.decide(
            np.array([distance, 0.0]),
            {"home": np.zeros(2)},
            0.8,
            battery,
            WindModel(wind, wind_std),
            energy,
            rng,
            0.0,
        ).evaluation.action.value
        if action != "CONTINUE_MISSION":
            return action
    return None


@pytest.mark.parametrize("name", ["high_risk", "headwind", "flight_slam"])
def test_px4_scenarios_can_actually_return_home(name):
    payload = yaml.safe_load((PX4_CONFIGS / f"{name}.yaml").read_text())
    planner = payload["uav_planner"]["ros__parameters"]
    telemetry = payload["uav_px4_telemetry"]["ros__parameters"]
    action = first_recovery(
        planner,
        planner["battery.capacity_wh"],
        telemetry["soc_uncertainty"],
        (telemetry["fallback_wind_north_mps"], telemetry["fallback_wind_east_mps"]),
        telemetry["fallback_wind_std_mps"],
    )
    assert action == "RETURN_HOME_DIRECT"


@pytest.mark.parametrize("wind_north", [0.0, 2.0, 4.0])
def test_gazebo_planner_returns_before_it_lands(wind_north):
    common = yaml.safe_load((SCENARIOS / "common.yaml").read_text())
    action = first_recovery(
        common["planner"], common["plant"]["capacity_wh"], 0.03, (wind_north, 0.0), 0.7
    )
    assert action == "RETURN_HOME_DIRECT"


def test_every_scenario_only_overrides_known_sections():
    common = yaml.safe_load((SCENARIOS / "common.yaml").read_text())
    names = {path.stem for path in SCENARIOS.glob("*.yaml")} - {"common"}
    assert {"nominal", "headwind_return", "alternate_site"} <= names
    for name in names:
        scenario = yaml.safe_load((SCENARIOS / f"{name}.yaml").read_text())
        assert set(scenario) <= set(common)
        waypoints = scenario["mission_manager"]["waypoints_ne_m"]
        assert waypoints and len(waypoints) % 2 == 0


def test_plant_torque_matches_the_motor_model():
    world = (ROOT / "src/uav_gazebo/worlds/rth_site.sdf.xacro").read_text()
    assert "<torque_coefficient>1.3677728e-7</torque_coefficient>" in world
    assert 0.016 * 8.54858e-06 == pytest.approx(1.3677728e-7)
