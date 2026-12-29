"""Unit tests for the ROS-free mission logic."""

import math

import pytest

from uav_sim.mission_logic import achievable_ground_speed, GuidanceConfig, MissionLogic

DT = 0.05


class PointMass:
    """Vehicle that follows the velocity command with a first-order lag."""

    def __init__(self, logic, wind=(0.0, 0.0)):
        self.logic = logic
        self.wind = wind
        self.position = [0.0, 0.0, 0.06]
        self.velocity = [0.0, 0.0, 0.0]
        self.log = []

    def run(self, seconds, decision='CONTINUE_MISSION', until=None, **kwargs):
        for i in range(int(seconds / DT)):
            if decision and i % 10 == 0:
                self.logic.apply_decision(decision, **kwargs)
            command = self.logic.step(tuple(self.position), tuple(self.velocity), self.wind, DT)
            target = command.velocity if command.motors else (0.0, 0.0, -3.0)
            for axis in range(3):
                self.velocity[axis] += (target[axis] - self.velocity[axis]) * DT / 0.4
                self.position[axis] += self.velocity[axis] * DT
            if self.position[2] <= 0.06:
                self.position[2] = 0.06
                self.velocity[2] = max(0.0, self.velocity[2])
            self.log.append((self.logic.phase, *self.position))
            if self.logic.phase == (until or 'FINISHED'):
                return


def make(waypoints=((100.0, 0.0),), **config):
    logic = MissionLogic(waypoints=list(waypoints), config=GuidanceConfig(**config))
    logic.start()
    return logic


def test_wind_triangle():
    assert achievable_ground_speed((1, 0), (-3, 0), 8, 0.5, 10) == pytest.approx(5)
    assert achievable_ground_speed((1, 0), (0, 4.8), 8, 0.5, 10) == pytest.approx(6.4)
    assert achievable_ground_speed((1, 0), (5, 0), 8, 0.5, 10) == 10
    assert achievable_ground_speed((1, 0), (-9, 0), 8, 0.5, 10) == 0.5
    assert achievable_ground_speed((1, 0), (0, 9), 8, 0.5, 10) == 0.5


def test_full_mission_lands_at_home():
    logic = make([(60.0, 0.0), (60.0, 40.0)])
    vehicle = PointMass(logic)
    vehicle.run(200)
    assert logic.outcome == 'HOME_LANDED'
    assert logic.recovery_reason == 'mission_complete'
    assert logic.progress == 1.0
    assert math.hypot(*vehicle.position[:2]) < 1.0
    assert max(row[3] for row in vehicle.log) < 13.0


def test_return_decision_is_latched():
    logic = make([(500.0, 0.0)])
    vehicle = PointMass(logic)
    vehicle.run(20)
    vehicle.run(1, 'RETURN_HOME_DIRECT')
    assert logic.phase == 'RETURN_HOME'
    vehicle.run(120, 'CONTINUE_MISSION')
    assert logic.outcome == 'HOME_LANDED'
    assert logic.progress < 1.0


def test_return_can_escalate_to_alternate_and_emergency():
    logic = make([(500.0, 0.0)])
    vehicle = PointMass(logic)
    vehicle.run(25)
    logic.apply_decision('RETURN_HOME_DIRECT')
    assert not logic.apply_decision('LAND_AT_ALTERNATE_SITE', (80.0, 20.0), 'field')
    assert logic.apply_decision('LAND_AT_ALTERNATE_SITE', (80.0, 20.0), 'field')
    vehicle.run(120, None)
    assert logic.outcome == 'ALTERNATE_LANDED'
    assert math.dist(vehicle.position[:2], (80.0, 20.0)) < 1.0


def test_emergency_landing_needs_confirmation_and_stays_in_place():
    logic = make([(500.0, 0.0)])
    vehicle = PointMass(logic)
    vehicle.run(20)
    assert not logic.apply_decision('EMERGENCY_LAND')
    logic.apply_decision('CONTINUE_MISSION')
    assert not logic.apply_decision('EMERGENCY_LAND')
    start = vehicle.position[0]
    assert logic.apply_decision('EMERGENCY_LAND')
    vehicle.run(60, None)
    assert logic.outcome == 'EMERGENCY_LANDED'
    assert abs(vehicle.position[0] - start) < 15.0


def test_silent_planner_triggers_return():
    logic = make([(500.0, 0.0)])
    vehicle = PointMass(logic)
    vehicle.run(120, None)
    assert logic.recovery_reason == 'decision_timeout'
    assert logic.outcome == 'HOME_LANDED'


def test_empty_battery_stops_the_motors():
    logic = make([(500.0, 0.0)])
    vehicle = PointMass(logic)
    vehicle.run(20)
    logic.power_lost()
    assert not logic.step(tuple(vehicle.position), (0, 0, 0), (0, 0), DT).motors
    vehicle.run(30)
    assert logic.outcome == 'BATTERY_DEPLETED'


def test_touchdown_away_from_the_site_is_not_reported_as_safe():
    logic = make()
    PointMass(logic).run(8)
    logic.apply_decision('RETURN_HOME_DIRECT')
    logic.phase = 'LANDING'
    # Resting on a 5 m roof, 20 m from home, while the descent is commanded.
    for _ in range(100):
        logic.step((20.0, 0.0, 5.0), (0.0, 0.0, 0.0), (0.0, 0.0), DT)
    assert logic.outcome == 'OFF_SITE_LANDED'


def test_speed_limit_and_hold():
    logic = make([(500.0, 0.0)])
    logic.airspeed_limit_mps = 4.0
    vehicle = PointMass(logic)
    vehicle.run(25)
    assert vehicle.velocity[0] == pytest.approx(4.0, abs=0.2)
    vehicle.run(10, 'HOLD_POSITION')
    assert logic.phase == 'HOLD'
    assert abs(vehicle.velocity[0]) < 0.2


def test_speed_limit_does_not_slow_a_recovery():
    logic = make([(500.0, 0.0)])
    vehicle = PointMass(logic)
    vehicle.run(30)
    logic.airspeed_limit_mps = 4.0
    vehicle.run(10, 'RETURN_HOME_DIRECT')
    assert vehicle.velocity[0] == pytest.approx(-8.0, abs=0.2)


@pytest.mark.parametrize('waypoints', [[], [(math.nan, 0.0)]])
def test_invalid_waypoints_are_rejected(waypoints):
    with pytest.raises(ValueError):
        MissionLogic(waypoints=waypoints)
