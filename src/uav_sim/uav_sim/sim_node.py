#!/usr/bin/env python3

'''ROS 2-native UAV flight dynamics used by the local simulation launch.

The node follows the same topic contract as the PX4 adapter. It is a controlled
simulator, not a physical-aircraft model.
'''

from __future__ import annotations

import math
import random

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node

from uav_interfaces.msg import (
    BatteryState,
    MissionSupervisorDecision,
    RTHDecision,
    UavState,
    WindState,
)


RECOVERY_ACTIONS = {
    'RETURN_HOME_DIRECT',
    'RETURN_HOME_ENERGY_OPTIMAL',
    'REROUTE_AROUND_HEADWIND',
    'LAND_AT_ALTERNATE_SITE',
    'EMERGENCY_LAND',
    'ABORT_MISSION',
}


class UAVSimNode(Node):
    '''Publish flight-like ROS 2 telemetry and execute supervisor decisions.'''

    def __init__(self) -> None:
        super().__init__('uav_sim')

        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('target_x_m', 450.0)
        self.declare_parameter('target_y_m', 0.0)
        self.declare_parameter('altitude_m', 10.0)
        self.declare_parameter('cruise_speed_mps', 8.0)
        self.declare_parameter('rth_speed_mps', 9.0)
        self.declare_parameter('initial_soc', 1.0)
        self.declare_parameter('battery_capacity_wh', 25.0)
        self.declare_parameter('battery_health', 1.0)
        self.declare_parameter('reserve_soc', 0.08)
        self.declare_parameter('base_wh_per_m', 0.012)
        self.declare_parameter('wind_north_mps', -2.0)
        self.declare_parameter('wind_east_mps', 0.5)
        self.declare_parameter('wind_std_mps', 0.8)
        self.declare_parameter('gust_amplitude_mps', 0.8)
        self.declare_parameter('gust_period_s', 20.0)
        self.declare_parameter('landing_radius_m', 3.0)
        self.declare_parameter('auto_rth_at_target', False)
        self.declare_parameter('seed', 7)
        self.declare_parameter('frame_id', 'rth_sim_map')

        self.rate_hz = float(self.get_parameter('rate_hz').value)
        if self.rate_hz <= 0.0:
            raise ValueError('rate_hz must be positive')
        self.dt_nominal = 1.0 / self.rate_hz
        self.target = (
            float(self.get_parameter('target_x_m').value),
            float(self.get_parameter('target_y_m').value),
        )
        self.altitude_m = max(0.0, float(self.get_parameter('altitude_m').value))
        self.cruise_speed = max(0.1, float(self.get_parameter('cruise_speed_mps').value))
        self.rth_speed = max(0.1, float(self.get_parameter('rth_speed_mps').value))
        self.capacity_wh = max(0.001, float(self.get_parameter('battery_capacity_wh').value))
        self.battery_health = min(
            1.0, max(0.01, float(self.get_parameter('battery_health').value))
        )
        self.reserve_soc = min(0.99, max(0.0, float(self.get_parameter('reserve_soc').value)))
        self.base_wh_per_m = max(0.0001, float(self.get_parameter('base_wh_per_m').value))
        self.wind_mean = (
            float(self.get_parameter('wind_north_mps').value),
            float(self.get_parameter('wind_east_mps').value),
        )
        self.wind_std = max(0.0, float(self.get_parameter('wind_std_mps').value))
        self.gust_amplitude = max(0.0, float(self.get_parameter('gust_amplitude_mps').value))
        self.gust_period = max(0.1, float(self.get_parameter('gust_period_s').value))
        self.landing_radius = max(0.1, float(self.get_parameter('landing_radius_m').value))
        self.auto_rth_at_target = bool(self.get_parameter('auto_rth_at_target').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.rng = random.Random(int(self.get_parameter('seed').value))

        self.state_pub = self.create_publisher(UavState, '/uav/state', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/uav/battery', 10)
        self.wind_pub = self.create_publisher(WindState, '/uav/wind', 10)
        self.path_pub = self.create_publisher(Path, '/uav/sim/trail', 10)
        self.odom_pub = self.create_publisher(Odometry, '/uav/sim/odometry', 10)
        self.create_subscription(
            MissionSupervisorDecision,
            '/uav/mission_supervisor/decision',
            self._decision_callback,
            10,
        )
        # Keep the legacy topic for compatibility with older launch files.
        self.create_subscription(RTHDecision, '/uav/rth_decision', self._legacy_rth_callback, 10)

        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.heading = 0.0
        self.soc = min(1.0, max(0.0, float(self.get_parameter('initial_soc').value)))
        self.mode = 'TAKEOFF'
        self.armed = True
        self.recovery_goal: tuple[float, float] | None = None
        self.last_decision_action = ''
        self.elapsed_s = 0.0
        self.last_clock_ns: int | None = None
        self.trail: list[PoseStamped] = []

        self.timer = self.create_timer(self.dt_nominal, self._update)
        self.get_logger().info(
            'ROS 2 simulation started: telemetry contract matches PX4 adapter; '
            f'target=({self.target[0]:.1f}, {self.target[1]:.1f})'
        )

    def _legacy_rth_callback(self, msg: RTHDecision) -> None:
        if msg.trigger_rth:
            self._activate_recovery('RETURN_HOME_DIRECT', (0.0, 0.0), msg.reason)

    def _decision_callback(self, msg: MissionSupervisorDecision) -> None:
        if not msg.recovery_action or msg.action not in RECOVERY_ACTIONS:
            return
        destination = (0.0, 0.0)
        if (
            msg.has_destination
            and math.isfinite(msg.destination_x)
            and math.isfinite(msg.destination_y)
        ):
            destination = (float(msg.destination_x), float(msg.destination_y))
        self._activate_recovery(msg.action, destination, msg.reason)

    def _activate_recovery(
        self, action: str, destination: tuple[float, float], reason: str
    ) -> None:
        if self.mode in {'LANDED', 'LANDING'}:
            return
        if self.mode not in {'RTH', 'DIVERT', 'EMERGENCY_LAND'}:
            self.recovery_goal = destination
            self.mode = 'EMERGENCY_LAND' if action in {'EMERGENCY_LAND', 'ABORT_MISSION'} else (
                'RTH' if destination == (0.0, 0.0) else 'DIVERT'
            )
            self.last_decision_action = action
            self.get_logger().warning(
                f'Executing ROS 2 recovery action={action} '
                f'destination={destination} reason={reason}'
            )

    def _wind(self) -> tuple[float, float]:
        gust = self.gust_amplitude * math.sin(2.0 * math.pi * self.elapsed_s / self.gust_period)
        north = self.wind_mean[0] + gust + self.rng.gauss(0.0, self.wind_std * 0.08)
        east = self.wind_mean[1] + 0.5 * gust + self.rng.gauss(0.0, self.wind_std * 0.08)
        return north, east

    def _advance(self, dt: float, wind_north: float, wind_east: float) -> None:
        if self.mode == 'LANDED':
            self.vx = self.vy = self.vz = 0.0
            return
        if self.mode == 'TAKEOFF':
            self.vx = self.vy = 0.0
            self.vz = min(1.5, max(0.0, self.altitude_m - self.z) / max(dt, 1e-6))
            self.z = min(self.altitude_m, self.z + self.vz * dt)
            if self.z >= self.altitude_m - 1e-3:
                self.z = self.altitude_m
                self.mode = 'MISSION'
            return

        goal = self.recovery_goal if self.recovery_goal is not None else self.target
        dx, dy = goal[0] - self.x, goal[1] - self.y
        distance = math.hypot(dx, dy)
        if self.mode == 'MISSION' and distance <= self.landing_radius:
            if self.auto_rth_at_target:
                self._activate_recovery('MISSION_COMPLETE_RTH', (0.0, 0.0), 'target reached')
                goal = (0.0, 0.0)
                dx, dy = -self.x, -self.y
                distance = math.hypot(dx, dy)
            else:
                self.mode = 'LANDING'
        elif self.mode in {'RTH', 'DIVERT', 'EMERGENCY_LAND'} and distance <= self.landing_radius:
            self.mode = 'LANDING'
        if self.mode == 'LANDING':
            self.vx = self.vy = 0.0
            self.vz = -min(1.5, self.z / max(dt, 1e-6))
            self.z = max(0.0, self.z + self.vz * dt)
            if self.z <= 1e-3:
                self.z = 0.0
                self.mode = 'LANDED'
                self.armed = False
            return
        if distance <= 1e-9:
            return

        speed = (
            self.rth_speed
            if self.mode in {'RTH', 'DIVERT', 'EMERGENCY_LAND'}
            else self.cruise_speed
        )
        self.vx = speed * dx / distance
        self.vy = speed * dy / distance
        actual_vx = self.vx + 0.12 * wind_north
        actual_vy = self.vy + 0.12 * wind_east
        step_distance = math.hypot(actual_vx * dt, actual_vy * dt)
        if step_distance >= distance:
            self.x, self.y = goal
            self.vx = self.vy = 0.0
        else:
            self.x += actual_vx * dt
            self.y += actual_vy * dt

    def _publish(self, wind_north: float, wind_east: float) -> None:
        stamp = self.get_clock().now().to_msg()
        distance_home = math.hypot(self.x, self.y)
        target_distance = max(1.0, math.hypot(*self.target))

        state = UavState()
        state.header.stamp = stamp
        state.header.frame_id = self.frame_id
        state.x, state.y, state.z = self.x, self.y, self.z
        state.vx, state.vy, state.vz = self.vx, self.vy, self.vz
        state.heading = self.heading
        state.distance_to_home = distance_home
        state.mission_progress = min(1.0, max(0.0, distance_home / target_distance))
        state.armed = self.armed
        state.nav_state = 0
        state.mission_mode = self.mode
        state.source = 'ros2_sim'
        self.state_pub.publish(state)

        battery = BatteryState()
        battery.header.stamp = stamp
        battery.header.frame_id = 'ros2_sim_battery'
        battery.soc = self.soc
        battery.soc_uncertainty = self.wind_std * 0.02 + 0.02
        battery.estimated_remaining_energy = self.soc * self.capacity_wh * self.battery_health
        battery.voltage_v = 16.8 * (0.85 + 0.15 * self.soc)
        battery.current_a = 8.0 if self.armed else 0.0
        battery.source = 'ros2_sim_battery'
        self.battery_pub.publish(battery)

        wind = WindState()
        wind.header.stamp = stamp
        wind.header.frame_id = self.frame_id
        wind.north_mps, wind.east_mps = wind_north, wind_east
        wind.std_mps = self.wind_std
        wind.vector_valid = True
        wind.speed = math.hypot(wind_north, wind_east)
        wind.direction = math.degrees(math.atan2(wind_east, wind_north)) % 360.0
        wind.gust_factor = max(1.0, wind.speed / max(0.1, math.hypot(*self.wind_mean)))
        wind.source = 'ros2_sim_wind'
        self.wind_pub.publish(wind)

        pose = PoseStamped()
        pose.header = state.header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = self.y, self.x, self.z
        pose.pose.orientation.w = 1.0
        self.trail.append(pose)
        self.trail = self.trail[-3000:]
        path = Path()
        path.header = state.header
        path.poses = self.trail
        self.path_pub.publish(path)

        odom = Odometry()
        odom.header = state.header
        odom.child_frame_id = 'ros2_sim_base_link'
        odom.pose.pose = pose.pose
        odom.twist.twist.linear.x = self.vy
        odom.twist.twist.linear.y = self.vx
        odom.twist.twist.linear.z = self.vz
        self.odom_pub.publish(odom)

    def _update(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        if self.last_clock_ns is None:
            dt = self.dt_nominal
        else:
            dt = (now_ns - self.last_clock_ns) * 1e-9
            if not math.isfinite(dt) or dt <= 0.0:
                dt = self.dt_nominal
            dt = min(0.25, max(0.001, dt))
        self.last_clock_ns = now_ns
        self.elapsed_s += dt

        wind_north, wind_east = self._wind()
        previous = (self.x, self.y, self.z)
        self._advance(dt, wind_north, wind_east)
        travelled = math.sqrt(
            (self.x - previous[0]) ** 2
            + (self.y - previous[1]) ** 2
            + (self.z - previous[2]) ** 2
        )
        airspeed = math.hypot(self.vx - wind_north, self.vy - wind_east)
        energy_wh = self.base_wh_per_m * max(
            travelled, airspeed * dt
        ) * (1.0 + 0.01 * airspeed * airspeed)
        if self.mode not in {'LANDED', 'TAKEOFF'}:
            self.soc = max(0.0, self.soc - energy_wh / (self.capacity_wh * self.battery_health))
        if self.soc <= self.reserve_soc * 0.25 and self.mode not in {
            'LANDED',
            'LANDING',
            'EMERGENCY_LAND',
        }:
            self._activate_recovery(
                'EMERGENCY_LAND', (self.x, self.y), 'simulated battery reserve exhausted'
            )
        self._publish(wind_north, wind_east)


def main(args=None) -> None:
    '''Run the ROS 2 simulator node.'''

    rclpy.init(args=args)
    node = UAVSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
