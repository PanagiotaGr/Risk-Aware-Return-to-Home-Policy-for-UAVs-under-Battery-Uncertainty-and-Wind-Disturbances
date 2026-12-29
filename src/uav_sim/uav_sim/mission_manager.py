"""Fly the Gazebo quadrotor and execute the supervisor's decisions."""

from __future__ import annotations

import math

from geometry_msgs.msg import Quaternion, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState as RawBattery
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger

from uav_interfaces.msg import MissionStatus, MissionSupervisorDecision, UavState, WindState
from uav_sim.mission_logic import GuidanceConfig, MissionLogic
from uav_sim.runtime import run


def yaw_from_quaternion(q) -> float:
    """Return the ENU yaw angle of a quaternion message."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def rotate_body_to_world(q, vector):
    """Rotate a body-frame vector into the world frame."""
    tx = 2.0 * (q.y * vector[2] - q.z * vector[1])
    ty = 2.0 * (q.z * vector[0] - q.x * vector[2])
    tz = 2.0 * (q.x * vector[1] - q.y * vector[0])
    return (
        vector[0] + q.w * tx + q.y * tz - q.z * ty,
        vector[1] + q.w * ty + q.z * tx - q.x * tz,
        vector[2] + q.w * tz + q.x * ty - q.y * tx,
    )


def rotate_world_to_body(q, vector):
    """Rotate a world-frame vector into the body frame."""
    return rotate_body_to_world(Quaternion(w=q.w, x=-q.x, y=-q.y, z=-q.z), vector)


def parse_waypoints(values) -> list[tuple[float, float]]:
    """Convert a flat ``[north, east, north, east, ...]`` list to pairs."""
    values = [float(v) for v in values]
    if not values or len(values) % 2:
        raise ValueError('waypoints_ne_m must contain north/east pairs')
    return list(zip(values[0::2], values[1::2]))


class MissionManager(Node):
    """
    Own the vehicle: publish its state and turn decisions into velocity commands.

    Gazebo data are ENU. The research stack uses x=north, y=east, z=up, so the
    conversion happens here and nowhere else.
    """

    def __init__(self) -> None:
        """Declare parameters and connect the vehicle interfaces."""
        super().__init__('mission_manager')
        defaults = GuidanceConfig()
        self.declare_parameter('waypoints_ne_m', [150.0, 0.0])
        self.declare_parameter('altitude_m', defaults.altitude_m)
        self.declare_parameter('cruise_airspeed_mps', defaults.cruise_airspeed_mps)
        self.declare_parameter('max_ground_speed_mps', defaults.max_ground_speed_mps)
        self.declare_parameter('auto_start', True)

        config = GuidanceConfig(
            altitude_m=float(self.get_parameter('altitude_m').value),
            cruise_airspeed_mps=float(self.get_parameter('cruise_airspeed_mps').value),
            max_ground_speed_mps=float(self.get_parameter('max_ground_speed_mps').value),
        )
        waypoints = parse_waypoints(self.get_parameter('waypoints_ne_m').value)
        self.logic = MissionLogic(waypoints=waypoints, config=config)
        self.auto_start = bool(self.get_parameter('auto_start').value)

        self.wind = (0.0, 0.0)
        self.have_wind = False
        self.have_battery = False
        self.last_time = None
        self.last_phase = ''

        self.cmd_pub = self.create_publisher(Twist, '/uav/cmd_vel', 10)
        self.motor_pub = self.create_publisher(Bool, '/uav/motors_enable', 10)
        self.state_pub = self.create_publisher(UavState, '/uav/state', 10)
        self.status_pub = self.create_publisher(MissionStatus, '/uav/mission/status', 10)

        self.create_subscription(
            Odometry, '/uav/odom', self._odometry, qos_profile_sensor_data
        )
        self.create_subscription(
            RawBattery, '/uav/battery_raw', self._battery, qos_profile_sensor_data
        )
        self.create_subscription(WindState, '/uav/wind', self._wind, 10)
        self.create_subscription(Float64, '/uav/speed_limit', self._speed_limit, 10)
        self.create_subscription(
            MissionSupervisorDecision,
            '/uav/mission_supervisor/decision',
            self._decision,
            10,
        )
        self.create_service(Trigger, '/uav/mission/start', self._start_service)
        self.create_service(Trigger, '/uav/mission/return_home', self._return_service)
        self.create_service(Trigger, '/uav/mission/land_now', self._land_service)
        self.get_logger().info(f'Mission manager ready with {len(waypoints)} waypoints.')

    def _wind(self, msg: WindState) -> None:
        if msg.vector_valid and math.isfinite(msg.north_mps) and math.isfinite(msg.east_mps):
            self.wind = (msg.north_mps, msg.east_mps)
            self.have_wind = True

    def _battery(self, msg: RawBattery) -> None:
        self.have_battery = True
        if msg.percentage <= 0.0:
            self.logic.power_lost()

    def _speed_limit(self, msg: Float64) -> None:
        if math.isfinite(msg.data) and msg.data > 0.0:
            self.logic.airspeed_limit_mps = msg.data

    def _decision(self, msg: MissionSupervisorDecision) -> None:
        destination = (msg.destination_x, msg.destination_y) if msg.has_destination else None
        if self.logic.apply_decision(msg.action, destination, msg.destination_name):
            self.get_logger().warning(
                f'Executing {msg.action}: phase={self.logic.phase} '
                f'P_safe_return={msg.probability_safe_return:.3f}'
            )

    def _start_service(self, _request, response):
        response.success = self.logic.start()
        response.message = self.logic.phase
        return response

    def _return_service(self, _request, response):
        response.success = self.logic.apply_decision('RETURN_HOME_DIRECT')
        response.message = self.logic.phase
        return response

    def _land_service(self, _request, response):
        self.logic.apply_decision('ABORT_MISSION')
        response.success = self.logic.apply_decision('ABORT_MISSION')
        response.message = self.logic.phase
        return response

    def _odometry(self, msg: Odometry) -> None:
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_time is None else now - self.last_time
        if self.last_time is not None and dt <= 0.0:
            return
        self.last_time = now

        pose = msg.pose.pose
        twist = msg.twist.twist.linear
        world_velocity = rotate_body_to_world(pose.orientation, (twist.x, twist.y, twist.z))
        position = (pose.position.y, pose.position.x, pose.position.z)
        velocity = (world_velocity[1], world_velocity[0], world_velocity[2])

        if self.auto_start and self.have_battery and self.have_wind:
            self.logic.start()
        command = self.logic.step(position, velocity, self.wind, dt)
        self._publish_command(command, pose)
        self._publish_state(msg.header.stamp, position, velocity, pose, command.motors)
        if self.logic.phase != self.last_phase:
            self.last_phase = self.logic.phase
            self.get_logger().info(
                f'Phase {self.logic.phase} at north={position[0]:.1f} east={position[1]:.1f} '
                f'{self.logic.recovery_reason} {self.logic.outcome}'
            )

    def _publish_command(self, command, pose) -> None:
        yaw = yaw_from_quaternion(pose.orientation)
        north, east, up = command.velocity
        cmd = Twist()
        # Gazebo's velocity controller reads the setpoint in the tilted body frame,
        # so rotating by yaw alone would lose altitude in fast forward flight.
        body = rotate_world_to_body(pose.orientation, (east, north, up))
        cmd.linear.x, cmd.linear.y, cmd.linear.z = body
        if command.track_xy is not None:
            d_north = command.track_xy[0] - pose.position.y
            d_east = command.track_xy[1] - pose.position.x
            if math.hypot(d_north, d_east) > 5.0:
                error = math.atan2(d_north, d_east) - yaw
                error = math.atan2(math.sin(error), math.cos(error))
                cmd.angular.z = max(-0.8, min(0.8, 1.2 * error))
        self.cmd_pub.publish(cmd)
        self.motor_pub.publish(Bool(data=command.motors))

    def _publish_state(self, stamp, position, velocity, pose, motors) -> None:
        state = UavState()
        state.header.stamp = stamp
        state.header.frame_id = 'rth_research_ned_xy'
        state.x, state.y, state.z = position
        state.vx, state.vy, state.vz = velocity
        state.heading = math.pi / 2.0 - yaw_from_quaternion(pose.orientation)
        state.distance_to_home = math.hypot(position[0], position[1])
        state.mission_progress = self.logic.progress
        state.armed = motors
        state.mission_mode = self.logic.phase
        state.source = 'gazebo'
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


def main(args=None) -> None:
    """Run the mission manager."""
    run(MissionManager, args)


if __name__ == '__main__':
    main()
