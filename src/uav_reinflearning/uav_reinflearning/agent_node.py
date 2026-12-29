"""Fly with, or shadow, a trained Q-learning return policy."""

from __future__ import annotations

import math
import os

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from uav_interfaces.msg import BatteryState, MissionSupervisorDecision, UavState, WindState
from uav_reinflearning.q_policy import headwind_home, QPolicy, RETURN


class UavRLAgent(Node):
    """
    Publish the greedy action of a tabular Q policy.

    With ``control`` false the node only publishes on ``/uav/rl/decision``, so
    it can run next to the risk-aware supervisor without affecting the flight.
    """

    def __init__(self) -> None:
        """Load the Q table and connect the topics."""
        super().__init__('uav_rl_agent')
        self.declare_parameter('q_table', '')
        self.declare_parameter('control', False)
        self.declare_parameter('decision_period_s', 0.5)
        path = str(self.get_parameter('q_table').value) or os.path.join(
            get_package_share_directory('uav_reinflearning'), 'config', 'q_table.json'
        )
        self.policy = QPolicy.load(path)
        control = bool(self.get_parameter('control').value)
        topic = '/uav/mission_supervisor/decision' if control else '/uav/rl/decision'

        self.state = None
        self.battery = None
        self.wind = None
        self.index = 0
        self.returning = False
        self.create_subscription(UavState, '/uav/state', self._set('state'), 10)
        self.create_subscription(BatteryState, '/uav/battery', self._set('battery'), 10)
        self.create_subscription(WindState, '/uav/wind', self._set('wind'), 10)
        self.pub = self.create_publisher(MissionSupervisorDecision, topic, 10)
        self.create_timer(float(self.get_parameter('decision_period_s').value), self._evaluate)
        self.get_logger().info(f'RL agent loaded {path}; publishing on {topic}')

    def _set(self, name):
        return lambda msg: setattr(self, name, msg)

    def _evaluate(self) -> None:
        if self.state is None or self.battery is None or self.wind is None:
            return
        if self.state.mission_mode in ('IDLE', 'TAKEOFF'):
            return
        headwind = headwind_home(
            (self.state.x, self.state.y), (self.wind.north_mps, self.wind.east_mps)
        )
        if not math.isfinite(self.battery.soc) or not math.isfinite(headwind):
            return
        action = self.policy.action(self.battery.soc, self.state.distance_to_home, headwind)
        self.returning = self.returning or action == RETURN

        msg = MissionSupervisorDecision()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'rth_research_ned_xy'
        msg.action = 'RETURN_HOME_DIRECT' if self.returning else 'CONTINUE_MISSION'
        msg.recovery_action = self.returning
        msg.has_destination = self.returning
        msg.destination_name = 'home' if self.returning else ''
        # The Q table holds rewards, not probabilities.
        for field in (
            'probability_safe_completion', 'probability_safe_return', 'safe_return_threshold',
            'expected_energy_wh', 'residual_energy_mean_wh', 'residual_energy_variance_wh2',
            'action_score',
        ):
            setattr(msg, field, math.nan)
        msg.decision_index = self.index
        msg.reason = f'q_learning greedy; headwind_home={headwind:.2f}'
        self.pub.publish(msg)
        self.index += 1


def main(args=None) -> None:
    """Run the RL agent."""
    rclpy.init(args=args)
    node = UavRLAgent()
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
