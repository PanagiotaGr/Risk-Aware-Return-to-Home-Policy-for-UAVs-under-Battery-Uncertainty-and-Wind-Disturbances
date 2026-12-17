#!/usr/bin/env python3
"""Deterministic PX4 offboard scenario driver for Gazebo SITL experiments."""

from __future__ import annotations

import math
import time

import rclpy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from px4_msgs.msg import VehicleCommandAck, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node

from risk_rth.planning.telemetry_freshness import fresh_receipt
from uav_interfaces.msg import BatteryState, MissionSupervisorDecision
from uav_px4.qos import px4_qos_profile


class DeterministicScenario(Node):
    """Fly a straight outbound leg and yield control on a recovery decision."""

    def __init__(self) -> None:
        super().__init__("uav_px4_scenario")
        self.declare_parameter("enabled", True)
        self.declare_parameter("target_x_m", 450.0)
        self.declare_parameter("target_y_m", 0.0)
        self.declare_parameter("altitude_m", 10.0)
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("warmup_setpoints", 20)
        self.declare_parameter("yield_hold_s", 1.0)
        self.declare_parameter("startup_status_max_age_s", 1.0)
        self.startup_status_max_age = float(self.get_parameter("startup_status_max_age_s").value)
        if not math.isfinite(self.startup_status_max_age) or not 0 < self.startup_status_max_age <= 2.0:
            raise ValueError("startup_status_max_age_s must be in (0, 2]")

        self.enabled = bool(self.get_parameter("enabled").value)
        self.target_offset = (
            float(self.get_parameter("target_x_m").value),
            float(self.get_parameter("target_y_m").value),
        )
        self.altitude_m = float(self.get_parameter("altitude_m").value)
        rate_hz = float(self.get_parameter("rate_hz").value)
        if rate_hz <= 2.0:
            raise ValueError("rate_hz must exceed 2 Hz for PX4 offboard control")
        self.warmup_setpoints = int(self.get_parameter("warmup_setpoints").value)
        if self.warmup_setpoints < 10:
            raise ValueError("warmup_setpoints must be at least 10")
        self.yield_hold_s = float(self.get_parameter("yield_hold_s").value)

        qos = px4_qos_profile()
        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            "/fmu/in/offboard_control_mode",
            qos,
        )
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint",
            qos,
        )
        self.command_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos,
        )
        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self._position_callback,
            qos,
        )
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v1", self._status_callback, qos)
        self.create_subscription(VehicleCommandAck, "/fmu/out/vehicle_command_ack", self._ack_callback, qos)
        self.create_subscription(
            MissionSupervisorDecision,
            "/uav/mission_supervisor/decision",
            self._decision_callback,
            10,
        )

        self.create_subscription(BatteryState, "/uav/battery", self._battery_callback, 10)
        self.battery_at = None

        self.local_position: VehicleLocalPosition | None = None
        self.home_ned: tuple[float, float, float] | None = None
        self.status = None
        self.status_at = 0.0
        self.position_at = 0.0
        self.last_command = 0.0
        self.last_wait_log = 0.0
        self.setpoint_counter = 0
        self.activated = False
        self.recovery_received = False
        self.recovery_received_ns: int | None = None

        self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            "Deterministic straight-line PX4/Gazebo scenario driver started."
        )

    def _position_callback(self, msg: VehicleLocalPosition) -> None:
        self.local_position = msg
        self.position_at = time.monotonic()
        if self.home_ned is None and msg.xy_valid and msg.z_valid:
            self.home_ned = (float(msg.x), float(msg.y), float(msg.z))

    def _battery_callback(self, msg: BatteryState) -> None:
        if msg.source == "px4_battery_status" and math.isfinite(msg.soc) and 0 <= msg.soc <= 1:
            self.battery_at = time.monotonic()
        else:
            self.battery_at = None

    def _status_callback(self, msg: VehicleStatus) -> None:
        self.status = msg
        self.status_at = time.monotonic()

    def _ack_callback(self, msg: VehicleCommandAck) -> None:
        if msg.command in (VehicleCommand.VEHICLE_CMD_DO_SET_MODE, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM):
            self.get_logger().info(f"PX4 command ack: command={msg.command} result={msg.result}")

    def _decision_callback(self, msg: MissionSupervisorDecision) -> None:
        if msg.recovery_action and not self.recovery_received:
            self.recovery_received = True
            self.recovery_received_ns = self.get_clock().now().nanoseconds
            self.get_logger().warning(
                f"Recovery decision {msg.action} received; yielding scenario control."
            )

    def _tick(self) -> None:
        if not self.enabled or self.home_ned is None or self.local_position is None:
            return

        if self.recovery_received:
            assert self.recovery_received_ns is not None
            elapsed = (
                self.get_clock().now().nanoseconds - self.recovery_received_ns
            ) * 1e-9
            if elapsed > self.yield_hold_s:
                return
            self._publish_offboard_heartbeat()
            self._publish_setpoint(
                float(self.local_position.x),
                float(self.local_position.y),
                float(self.local_position.z),
            )
            return

        self._publish_offboard_heartbeat()
        home_x, home_y, home_z = self.home_ned
        self._publish_setpoint(
            home_x + self.target_offset[0],
            home_y + self.target_offset[1],
            home_z - self.altitude_m,
        )

        now = time.monotonic()
        if self.activated:
            return
        if (
            self.status is None
            or now - self.status_at > self.startup_status_max_age
            or now - self.position_at > 0.5
        ):
            self.setpoint_counter = 0
            if now - self.last_wait_log >= 5.0:
                self.last_wait_log = now
                self.get_logger().info(
                    f"Startup feedback age: status={now - self.status_at:.3f}s "
                    f"position={now - self.position_at:.3f}s"
                )
            return
        if not self.local_position.xy_valid or not self.local_position.z_valid:
            self.setpoint_counter = 0
            return
        self.setpoint_counter += 1
        if self.setpoint_counter < self.warmup_setpoints or now - self.last_command < 1.0:
            return
        offboard = self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if offboard and armed:
            self.activated = True
            self.get_logger().info("PX4 confirmed OFFBOARD and armed.")
            return
        self.last_command = now
        if not offboard:
            self._set_offboard_mode()
        elif self.status.pre_flight_checks_pass and fresh_receipt(self.battery_at, now, 3.0):
            self._arm()
        else:
            self.get_logger().info(
                f"Startup blocked: preflight={self.status.pre_flight_checks_pass} "
                f"battery_fresh={fresh_receipt(self.battery_at, now, 3.0)} "
                f"battery_age_s={now - self.battery_at if self.battery_at is not None else -1:.3f} "
                f"armed={armed} GCS_lost={self.status.gcs_connection_lost}"
            )

    def _publish_offboard_heartbeat(self) -> None:
        msg = OffboardControlMode()
        msg.timestamp = self._timestamp_us()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.thrust_and_torque = False
        msg.direct_actuator = False
        self.offboard_pub.publish(msg)

    def _publish_setpoint(self, x: float, y: float, z: float) -> None:
        msg = TrajectorySetpoint()
        msg.timestamp = self._timestamp_us()
        msg.position = [float(x), float(y), float(z)]
        nan = float("nan")
        msg.velocity = [nan, nan, nan]
        msg.acceleration = [nan, nan, nan]
        msg.jerk = [nan, nan, nan]
        msg.yaw = 0.0
        msg.yawspeed = nan
        self.setpoint_pub.publish(msg)

    def _set_offboard_mode(self) -> None:
        self._publish_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,
            param2=6.0,
        )

    def _arm(self) -> None:
        self._publish_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0,
        )

    def _publish_command(
        self,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
    ) -> None:
        msg = VehicleCommand()
        msg.timestamp = self._timestamp_us()
        msg.command = int(command)
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.confirmation = 0
        msg.from_external = True
        self.command_pub.publish(msg)

    def _timestamp_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DeterministicScenario()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
