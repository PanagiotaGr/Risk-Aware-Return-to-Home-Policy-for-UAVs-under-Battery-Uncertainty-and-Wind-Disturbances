#!/usr/bin/env python3
"""Automated end-to-end probe for the PX4/Gazebo SITL integration."""

from __future__ import annotations

import sys
import time
from pathlib import Path

import rclpy
from px4_msgs.msg import VehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from uav_interfaces.msg import MissionSupervisorDecision, UavState
from uav_px4.qos import px4_qos_profile
from uav_px4.return_progress import ReturnProgress


class SitlProbe(Node):
    """Require telemetry, a supervisor action, and the corresponding PX4 mode."""

    def __init__(self) -> None:
        super().__init__("uav_px4_sitl_probe")
        self.declare_parameter("timeout_s", 120.0)
        self.declare_parameter("expected_action", "RETURN_HOME_DIRECT")
        self.declare_parameter("expected_px4_mode", "AUTO_RTL")

        self.timeout_s = float(self.get_parameter("timeout_s").value)
        self.expected_action = str(self.get_parameter("expected_action").value)
        self.expected_px4_mode = str(self.get_parameter("expected_px4_mode").value)
        self.declare_parameter("require_home_disarm", False)
        self.require_home_disarm = bool(self.get_parameter("require_home_disarm").value)
        self.progress = ReturnProgress()
        self.started = time.monotonic()
        self.seen_state = False
        self.seen_expected_action = False
        self.px4_mode = ""
        self.exit_code = 2

        self.create_subscription(UavState, "/uav/state", self._state_callback, 10)
        self.create_subscription(
            MissionSupervisorDecision,
            "/uav/mission_supervisor/decision",
            self._decision_callback,
            10,
        )
        self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v1",
            self._status_callback,
            px4_qos_profile(),
        )
        self.create_timer(0.25, self._check)
        self.declare_parameter("ready_file", "")
        ready_file = str(self.get_parameter("ready_file").value)
        if ready_file:
            # Signal that the probe has constructed its ROS subscriptions.
            Path(ready_file).touch(exist_ok=False)

    def _state_callback(self, _msg: UavState) -> None:
        self.seen_state = True
        if _msg.source == "px4_sitl":
            self.progress.state(_msg.x, _msg.y, _msg.z, _msg.armed)

    def _decision_callback(self, msg: MissionSupervisorDecision) -> None:
        self.progress.action(msg.action)
        if msg.action == self.expected_action:
            self.seen_expected_action = True

    def _status_callback(self, msg: VehicleStatus) -> None:
        if msg.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_RTL:
            self.px4_mode = "AUTO_RTL"
        elif msg.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
            self.px4_mode = "AUTO_LAND"
        elif msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.px4_mode = "OFFBOARD"
        else:
            self.px4_mode = f"NAV_{int(msg.nav_state)}"
        self.progress.mode(self.px4_mode)

    def _check(self) -> None:
        mode_ok = not self.expected_px4_mode or self.px4_mode == self.expected_px4_mode
        transition_ok = self.seen_state and self.seen_expected_action and mode_ok
        passed = self.progress.home_disarmed if self.require_home_disarm else transition_ok
        if passed:
            self.get_logger().info(
                "SITL probe passed: ordered home disarm observed."
                if self.require_home_disarm
                else "SITL probe passed: telemetry, supervisor decision, and PX4 mode observed."
            )
            self.exit_code = 0
            rclpy.shutdown()
            return

        if time.monotonic() - self.started > self.timeout_s:
            self.get_logger().error(
                "SITL probe timed out: "
                f"state={self.seen_state} action={self.seen_expected_action} "
                f"px4_mode={self.px4_mode} outbound={self.progress.outbound} "
                f"rtl_after_decision={self.progress.rtl} home_disarmed={self.progress.home_disarmed}"
            )
            self.exit_code = 2
            rclpy.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SitlProbe()
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass
    finally:
        exit_code = node.exit_code
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
