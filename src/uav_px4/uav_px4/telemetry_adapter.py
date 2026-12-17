#!/usr/bin/env python3
"""Adapt PX4 SITL telemetry to the research-facing ROS 2 interfaces."""

from __future__ import annotations

import math

import rclpy
from px4_msgs.msg import BatteryStatus as Px4BatteryStatus
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus, Wind
from rclpy.node import Node

from risk_rth.planning.telemetry_freshness import usable_battery
from uav_interfaces.msg import BatteryState, UavState, WindState
from uav_px4.qos import px4_qos_profile


def finite_or(value: float, fallback: float) -> float:
    """Return a finite value or a documented fallback."""
    return float(value) if math.isfinite(float(value)) else float(fallback)


def polar_from_ne(north_mps: float, east_mps: float) -> tuple[float, float]:
    """Return speed and clockwise-from-north direction for a N/E wind vector."""
    speed = math.hypot(north_mps, east_mps)
    direction = (math.degrees(math.atan2(east_mps, north_mps)) + 360.0) % 360.0
    return speed, direction


def research_xyz_from_ned(
    x_north: float,
    y_east: float,
    z_down: float,
    origin_ned: tuple[float, float, float],
) -> tuple[float, float, float]:
    """Convert PX4 local NED to the research frame (north, east, up)."""
    origin_x, origin_y, origin_z = origin_ned
    return x_north - origin_x, y_east - origin_y, -(z_down - origin_z)


class Px4TelemetryAdapter(Node):
    """Translate PX4 local-NED telemetry into the repository's ROS interfaces.

    Horizontal research coordinates preserve PX4 NED axes (x=north, y=east).
    Vertical position is positive-up. Positions are made relative to the first
    valid local-position sample, treated as the SITL integration home origin.
    """

    def __init__(self) -> None:
        super().__init__("uav_px4_telemetry")

        self.declare_parameter("target_distance_m", 450.0)
        self.declare_parameter("soc_uncertainty", 0.03)
        self.declare_parameter("fallback_wind_north_mps", 0.0)
        self.declare_parameter("fallback_wind_east_mps", 0.0)
        self.declare_parameter("fallback_wind_std_mps", 0.5)
        self.declare_parameter("wind_stale_s", 2.0)

        self.target_distance_m = float(self.get_parameter("target_distance_m").value)
        if self.target_distance_m <= 0.0:
            raise ValueError("target_distance_m must be positive")
        self.soc_uncertainty = float(self.get_parameter("soc_uncertainty").value)
        if self.soc_uncertainty < 0.0:
            raise ValueError("soc_uncertainty must be non-negative")
        self.wind_stale_s = float(self.get_parameter("wind_stale_s").value)
        if self.wind_stale_s <= 0.0:
            raise ValueError("wind_stale_s must be positive")

        self.state_pub = self.create_publisher(UavState, "/uav/state", 10)
        self.battery_pub = self.create_publisher(BatteryState, "/uav/battery", 10)
        self.wind_pub = self.create_publisher(WindState, "/uav/wind", 10)

        qos = px4_qos_profile()
        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self._position_callback,
            qos,
        )
        self.create_subscription(
            Px4BatteryStatus,
            "/fmu/out/battery_status_v1",
            self._battery_callback,
            qos,
        )
        self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v1",
            self._status_callback,
            qos,
        )
        self.create_subscription(Wind, "/fmu/out/wind", self._wind_callback, qos)

        self.origin_ned: tuple[float, float, float] | None = None
        self.status: VehicleStatus | None = None
        self.last_wind_ns: int | None = None
        self.last_battery_valid: bool | None = None
        self.create_timer(0.5, self._publish_fallback_wind)

        self.get_logger().info("PX4 telemetry adapter started (SITL only).")

    @staticmethod
    def mode_name(nav_state: int) -> str:
        mapping = {
            VehicleStatus.NAVIGATION_STATE_MANUAL: "MANUAL",
            VehicleStatus.NAVIGATION_STATE_ALTCTL: "ALTCTL",
            VehicleStatus.NAVIGATION_STATE_POSCTL: "POSCTL",
            VehicleStatus.NAVIGATION_STATE_AUTO_MISSION: "AUTO_MISSION",
            VehicleStatus.NAVIGATION_STATE_AUTO_LOITER: "AUTO_LOITER",
            VehicleStatus.NAVIGATION_STATE_AUTO_RTL: "AUTO_RTL",
            VehicleStatus.NAVIGATION_STATE_OFFBOARD: "OFFBOARD",
            VehicleStatus.NAVIGATION_STATE_AUTO_TAKEOFF: "AUTO_TAKEOFF",
            VehicleStatus.NAVIGATION_STATE_AUTO_LAND: "AUTO_LAND",
        }
        return mapping.get(int(nav_state), f"NAV_{int(nav_state)}")

    def _status_callback(self, msg: VehicleStatus) -> None:
        self.status = msg

    def _position_callback(self, msg: VehicleLocalPosition) -> None:
        if not msg.xy_valid or not msg.z_valid:
            return
        if self.origin_ned is None:
            self.origin_ned = (float(msg.x), float(msg.y), float(msg.z))
            self.get_logger().info(
                "Captured first valid PX4 local position as integration home origin."
            )

        x, y, z_up = research_xyz_from_ned(
            float(msg.x),
            float(msg.y),
            float(msg.z),
            self.origin_ned,
        )
        distance = math.hypot(x, y)

        out = UavState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "rth_research_ned_xy"
        out.x = x
        out.y = y
        out.z = z_up
        out.vx = finite_or(msg.vx, 0.0)
        out.vy = finite_or(msg.vy, 0.0)
        out.vz = -finite_or(msg.vz, 0.0)
        out.heading = finite_or(msg.heading, 0.0)
        out.distance_to_home = distance
        out.mission_progress = min(1.0, max(0.0, distance / self.target_distance_m))
        if self.status is not None:
            out.armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
            out.nav_state = int(self.status.nav_state)
            out.mission_mode = self.mode_name(self.status.nav_state)
        else:
            out.armed = False
            out.nav_state = 0
            out.mission_mode = "UNKNOWN"
        out.source = "px4_sitl"
        self.state_pub.publish(out)

    def _battery_callback(self, msg: Px4BatteryStatus) -> None:
        remaining = float(msg.remaining)
        valid = usable_battery(msg.connected, remaining, msg.faults, msg.is_powering_off)
        if valid != self.last_battery_valid:
            self.get_logger().info(
                f"Battery validity transition: valid={valid} connected={msg.connected} "
                f"remaining={remaining} faults={msg.faults} powering_off={msg.is_powering_off}"
            )
            self.last_battery_valid = valid
        # Deliver an explicit invalidation instead of retaining the last valid fraction.

        out = BatteryState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "px4_battery"
        out.soc = remaining if valid else float('nan')
        out.soc_uncertainty = self.soc_uncertainty
        remaining_wh = float(msg.remaining_capacity_wh)
        out.estimated_remaining_energy = (
            remaining_wh if math.isfinite(remaining_wh) else float("nan")
        )
        out.voltage_v = finite_or(msg.voltage_v, float("nan"))
        out.current_a = msg.current_a if math.isfinite(msg.current_a) and msg.current_a >= 0 else float("nan")
        out.source = "px4_battery_status" if valid else "px4_battery_invalid"
        self.battery_pub.publish(out)

    def _wind_callback(self, msg: Wind) -> None:
        north = finite_or(msg.windspeed_north, 0.0)
        east = finite_or(msg.windspeed_east, 0.0)
        variance_n = max(0.0, finite_or(msg.variance_north, 0.0))
        variance_e = max(0.0, finite_or(msg.variance_east, 0.0))
        variance_mean = 0.5 * (variance_n + variance_e)
        fallback_std = float(self.get_parameter("fallback_wind_std_mps").value)
        std = math.sqrt(variance_mean) if variance_mean > 0.0 else fallback_std
        self._publish_wind(north, east, std, "px4_ekf2_wind")
        self.last_wind_ns = self.get_clock().now().nanoseconds

    def _publish_fallback_wind(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        stale = self.last_wind_ns is None or (
            (now_ns - self.last_wind_ns) * 1e-9 > self.wind_stale_s
        )
        if not stale:
            return
        self._publish_wind(
            float(self.get_parameter("fallback_wind_north_mps").value),
            float(self.get_parameter("fallback_wind_east_mps").value),
            float(self.get_parameter("fallback_wind_std_mps").value),
            "configured_fallback",
        )

    def _publish_wind(self, north: float, east: float, std: float, source: str) -> None:
        speed, direction = polar_from_ne(north, east)
        out = WindState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "rth_research_ned_xy"
        out.north_mps = north
        out.east_mps = east
        out.std_mps = max(0.0, std)
        out.vector_valid = True
        out.speed = speed
        out.direction = direction
        out.gust_factor = 1.0
        out.source = source
        self.wind_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Px4TelemetryAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
