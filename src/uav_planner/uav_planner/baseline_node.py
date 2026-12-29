"""Run the repository's baseline return policies as a ROS 2 decision source."""

from __future__ import annotations

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.policies import (DeterministicEnergyPolicy, DistanceBasedPolicy,
                                        FixedBatteryThresholdPolicy)
from uav_interfaces.msg import BatteryState, MissionSupervisorDecision, UavState, WindState


class BaselinePlanner(Node):
    """Publish decisions of a simple baseline on the supervisor topic."""

    def __init__(self) -> None:
        """Select the baseline and connect the same inputs as the risk planner."""
        super().__init__('uav_planner')
        self.declare_parameter('policy', 'fixed_battery')
        self.declare_parameter('threshold_soc', 0.30)
        self.declare_parameter('max_distance_m', 350.0)
        self.declare_parameter('decision_period_s', 0.5)
        self.declare_parameter('battery.capacity_wh', 10.0)
        self.declare_parameter('battery.reserve_soc', 0.08)
        self.declare_parameter('energy.base_wh_per_m', 0.012)
        self.declare_parameter('energy.airspeed_mps', 8.0)
        self.declare_parameter('energy.headwind_gain', 0.08)
        self.declare_parameter('energy.crosswind_gain', 0.03)
        self.declare_parameter('energy.safety_factor', 1.15)

        name = str(self.get_parameter('policy').value)
        policies = {
            'fixed_battery': FixedBatteryThresholdPolicy(self._value('threshold_soc')),
            'distance': DistanceBasedPolicy(self._value('max_distance_m')),
            'deterministic_energy': DeterministicEnergyPolicy(),
        }
        if name not in policies:
            raise ValueError(f'unknown baseline policy {name!r}; choose from {sorted(policies)}')
        self.policy = policies[name]
        self.battery_model = BatteryModel(
            capacity_wh=self._value('battery.capacity_wh'),
            reserve_soc=self._value('battery.reserve_soc'),
        )
        self.energy = EnergyModel(
            base_wh_per_m=self._value('energy.base_wh_per_m'),
            airspeed_mps=self._value('energy.airspeed_mps'),
            headwind_gain=self._value('energy.headwind_gain'),
            crosswind_gain=self._value('energy.crosswind_gain'),
            safety_factor=self._value('energy.safety_factor'),
        )
        self.state = None
        self.battery = None
        self.wind = None
        self.index = 0
        self.returning = False
        self.create_subscription(UavState, '/uav/state', self._set('state'), 10)
        self.create_subscription(BatteryState, '/uav/battery', self._set('battery'), 10)
        self.create_subscription(WindState, '/uav/wind', self._set('wind'), 10)
        self.pub = self.create_publisher(
            MissionSupervisorDecision, '/uav/mission_supervisor/decision', 10
        )
        self.create_timer(self._value('decision_period_s'), self._evaluate)
        self.get_logger().info(f'Baseline policy {self.policy.name} started.')

    def _value(self, name) -> float:
        return float(self.get_parameter(name).value)

    def _set(self, name):
        return lambda msg: setattr(self, name, msg)

    def _evaluate(self) -> None:
        if self.state is None or self.battery is None or self.wind is None:
            return
        if not math.isfinite(self.battery.soc):
            return
        should_return, _ = self.policy.should_return(
            np.array([self.state.x, self.state.y]),
            np.zeros(2),
            self.battery.soc,
            self.battery_model,
            WindModel(mean_xy_mps=(self.wind.north_mps, self.wind.east_mps)),
            self.energy,
            np.random.default_rng(0),
            0.0,
        )
        self.returning = self.returning or bool(should_return)
        msg = MissionSupervisorDecision()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'rth_research_ned_xy'
        msg.action = 'RETURN_HOME_DIRECT' if self.returning else 'CONTINUE_MISSION'
        msg.recovery_action = self.returning
        msg.has_destination = self.returning
        msg.destination_name = 'home' if self.returning else ''
        # A baseline has no probability estimate; say so instead of inventing one.
        for field in (
            'probability_safe_completion', 'probability_safe_return', 'safe_return_threshold',
            'expected_energy_wh', 'residual_energy_mean_wh', 'residual_energy_variance_wh2',
            'action_score',
        ):
            setattr(msg, field, math.nan)
        msg.decision_index = self.index
        msg.reason = f'baseline {self.policy.name}'
        self.pub.publish(msg)
        self.index += 1


def main(args=None) -> None:
    """Run the baseline planner."""
    rclpy.init(args=args)
    node = BaselinePlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
