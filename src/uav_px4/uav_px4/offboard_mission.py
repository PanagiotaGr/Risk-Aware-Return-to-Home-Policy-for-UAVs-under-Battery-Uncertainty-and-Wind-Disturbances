"""Fly the return-to-home mission through PX4 in Offboard mode (simulation only)."""

from __future__ import annotations

import math

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState as RawBattery

from uav_interfaces.msg import (
    MissionStatus,
    MissionSupervisorDecision,
    UavState,
    WindState,
)
from uav_px4.qos import px4_qos_profile
from uav_sim.mission_logic import GuidanceConfig, MissionLogic
from uav_sim.mission_manager import parse_waypoints
from uav_sim.runtime import run

ARMED = VehicleStatus.ARMING_STATE_ARMED
OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD


class OffboardMission(Node):
    """
    Drive PX4 with velocity setpoints and let PX4 land and disarm.

    PX4 owns estimation (EKF2 on simulated GPS, IMU, barometer and compass),
    attitude and velocity control, preflight checks and landing detection. This
    node owns the mission state machine, as ``mission_manager`` does without PX4.
    """

    def __init__(self) -> None:
        """Declare parameters and connect PX4 and the research topics."""
        super().__init__('mission_manager')
        self.declare_parameter('waypoints_ne_m', [150.0, 0.0])
        self.declare_parameter('altitude_m', 15.0)
        self.declare_parameter('cruise_airspeed_mps', 8.0)
        self.declare_parameter('max_ground_speed_mps', 10.0)

        def value(name):
            return self.get_parameter(name).value

        self.logic = MissionLogic(
            waypoints=parse_waypoints(value('waypoints_ne_m')),
            config=GuidanceConfig(
                altitude_m=float(value('altitude_m')),
                cruise_airspeed_mps=float(value('cruise_airspeed_mps')),
                max_ground_speed_mps=float(value('max_ground_speed_mps')),
                integral_gain=0.0,  # PX4's velocity controller already integrates.
            ),
        )
        self.status = None
        self.local = None
        self.origin = None
        self.wind = None
        self.have_battery = False
        self.last_time_us = None
        self.last_request_us = 0
        self.ready_since_us = None
        self.land_requested = False
        self.yaw = 0.0
        self.last_phase = ''

        qos = px4_qos_profile()
        self.mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos
        )
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos
        )
        self.command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos
        )
        self.state_pub = self.create_publisher(UavState, '/uav/state', 10)
        self.status_pub = self.create_publisher(MissionStatus, '/uav/mission/status', 10)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self._status, qos
        )
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self._position, qos
        )
        self.create_subscription(
            RawBattery, '/uav/battery_raw', self._battery, qos_profile_sensor_data
        )
        self.create_subscription(WindState, '/uav/wind', self._wind, 10)
        self.create_subscription(
            MissionSupervisorDecision,
            '/uav/mission_supervisor/decision',
            self._decision,
            10,
        )
        self.get_logger().info('PX4 Offboard mission ready; waiting for preflight checks.')

    def _wind(self, msg) -> None:
        if msg.vector_valid:
            self.wind = (msg.north_mps, msg.east_mps)

    def _battery(self, msg) -> None:
        self.have_battery = True
        if msg.percentage <= 0.0:
            self.logic.power_lost()

    def _decision(self, msg) -> None:
        destination = (msg.destination_x, msg.destination_y) if msg.has_destination else None
        if self.logic.apply_decision(msg.action, destination, msg.destination_name):
            self.get_logger().warning(
                f'Executing {msg.action}: P_safe_return={msg.probability_safe_return:.3f}'
            )

    def _status(self, msg) -> None:
        self.status = msg

    def _position(self, msg) -> None:
        if not (msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid):
            return
        now = int(msg.timestamp)
        dt = 0.0 if self.last_time_us is None else (now - self.last_time_us) * 1e-6
        if self.last_time_us is not None and dt < 0.02:
            return
        self.last_time_us = now
        armed = self.status is not None and self.status.arming_state == ARMED
        if self.origin is None or (self.logic.phase == 'IDLE' and not armed):
            # EKF2 still settles on the ground: home is where the vehicle arms.
            self.origin = (msg.x, msg.y, msg.z)
            self.yaw = msg.heading
        position = (msg.x - self.origin[0], msg.y - self.origin[1], self.origin[2] - msg.z)
        velocity = (msg.vx, msg.vy, -msg.vz)

        if self.logic.phase == 'IDLE':
            self._prepare(now, armed)
        elif self.logic.phase == 'LANDING':
            self._land(now, armed, position)
        elif self.logic.phase != 'FINISHED':
            command = self.logic.step(position, velocity, self.wind or (0.0, 0.0), dt)
            if self.logic.phase == 'POWER_LOST':
                self._cut_motors(now, armed)
            elif self.logic.phase not in ('LANDING', 'FINISHED'):
                self._send_setpoint(now, command, position, dt)
        self._publish(position, velocity, msg.heading, armed)

    def _prepare(self, now, armed) -> None:
        """Stream setpoints, then ask PX4 for Offboard mode and arming."""
        self._send_velocity(now, (0.0, 0.0, 0.0))
        ready = (
            self.status is not None
            and self.status.pre_flight_checks_pass
            and self.wind is not None
            and self.have_battery
        )
        if not ready and not armed:
            self.ready_since_us = None
            return
        self.ready_since_us = self.ready_since_us or now
        if now - self.ready_since_us < 2_000_000:
            return
        if armed and self.status.nav_state == OFFBOARD:
            self.logic.start()
        elif now - self.last_request_us > 1_000_000:
            self.last_request_us = now
            if self.status.nav_state != OFFBOARD:
                self._command(now, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            else:
                self._command(now, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def _land(self, now, armed, position) -> None:
        """Hand over to PX4's own landing; it detects the ground and disarms."""
        if not armed:
            self.logic.touchdown(position)
        elif self.status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
            self._send_velocity(now, (0.0, 0.0, 0.0))
            if now - self.last_request_us > 1_000_000:
                self.last_request_us = now
                self._command(now, VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def _cut_motors(self, now, armed) -> None:
        """Force PX4 to disarm: an empty battery cannot power the motors."""
        if armed and now - self.last_request_us > 200_000:
            self.last_request_us = now
            force = 21196.0
            self._command(now, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, force)

    def _send_setpoint(self, now, command, position, dt) -> None:
        if command.track_xy is not None:
            north = command.track_xy[0] - position[0]
            east = command.track_xy[1] - position[1]
            if math.hypot(north, east) > 5.0:
                error = math.atan2(east, north) - self.yaw
                error = math.atan2(math.sin(error), math.cos(error))
                self.yaw += max(-0.9 * dt, min(0.9 * dt, error))
        self._send_velocity(now, command.velocity)

    def _send_velocity(self, now, velocity) -> None:
        self.mode_pub.publish(OffboardControlMode(timestamp=now, velocity=True))
        nan = [math.nan] * 3
        self.setpoint_pub.publish(
            TrajectorySetpoint(
                timestamp=now,
                position=nan,
                velocity=[float(velocity[0]), float(velocity[1]), float(-velocity[2])],
                acceleration=nan,
                jerk=nan,
                yaw=math.atan2(math.sin(self.yaw), math.cos(self.yaw)),
                yawspeed=math.nan,
            )
        )

    def _command(self, now, command, param1=0.0, param2=0.0) -> None:
        self.command_pub.publish(
            VehicleCommand(
                timestamp=now,
                command=command,
                param1=param1,
                param2=param2,
                target_system=1,
                target_component=1,
                source_system=1,
                source_component=1,
                from_external=True,
            )
        )

    def _publish(self, position, velocity, heading, armed) -> None:
        state = UavState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.header.frame_id = 'rth_research_ned_xy'
        state.x, state.y, state.z = (float(v) for v in position)
        state.vx, state.vy, state.vz = (float(v) for v in velocity)
        state.heading = float(heading)
        state.distance_to_home = math.hypot(position[0], position[1])
        state.mission_progress = self.logic.progress
        state.armed = armed
        state.nav_state = int(self.status.nav_state) if self.status else 0
        state.mission_mode = self.logic.phase
        state.source = 'px4_gazebo'
        self.state_pub.publish(state)

        status = MissionStatus()
        status.header = state.header
        status.phase = self.logic.phase
        status.outcome = self.logic.outcome
        status.recovery_reason = self.logic.recovery_reason
        status.waypoint_index = self.logic.waypoint_index
        status.waypoint_count = len(self.logic.waypoints)
        status.mission_progress = self.logic.progress
        status.finished = self.logic.phase == 'FINISHED'
        self.status_pub.publish(status)
        if self.logic.phase != self.last_phase:
            self.last_phase = self.logic.phase
            self.get_logger().info(
                f'Phase {self.logic.phase} at north={position[0]:.1f} east={position[1]:.1f} '
                f'{self.logic.recovery_reason} {self.logic.outcome}'
            )


def main(args=None) -> None:
    """Run the Offboard mission."""
    run(OffboardMission, args)


if __name__ == '__main__':
    main()
