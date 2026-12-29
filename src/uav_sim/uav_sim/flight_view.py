"""Publish TF, trail and markers so RViz2 shows the live flight."""

from __future__ import annotations

from collections import deque
import math

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster
from uav_interfaces.msg import BatteryState, MissionStatus, MissionSupervisorDecision, WindState
from uav_sim.runtime import run
from visualization_msgs.msg import Marker, MarkerArray

FRAME = 'odom'


class FlightView(Node):
    """Read-only visualisation; it never commands the vehicle."""

    def __init__(self) -> None:
        """Declare the static sites and connect the topics."""
        super().__init__('flight_view')
        self.declare_parameter('waypoints_ne_m', [150.0, 0.0])
        self.declare_parameter('alternate_sites', '')
        self.declare_parameter('altitude_m', 12.0)
        values = list(self.get_parameter('waypoints_ne_m').value)
        self.waypoints = list(zip(values[0::2], values[1::2]))
        self.altitude = float(self.get_parameter('altitude_m').value)
        self.alternates = []
        for item in str(self.get_parameter('alternate_sites').value).split(';'):
            if item.strip():
                name, north, east = item.split(':')
                self.alternates.append((name.strip(), float(north), float(east)))

        self.trail = deque(maxlen=5000)
        self.position = None
        self.battery = None
        self.decision = None
        self.status = None
        self.wind = None
        self.tf = TransformBroadcaster(self)
        self.path_pub = self.create_publisher(Path, '/uav/viz/trail', 5)
        self.marker_pub = self.create_publisher(MarkerArray, '/uav/viz/markers', 5)
        self.create_subscription(Odometry, '/uav/odom', self._odom, qos_profile_sensor_data)
        self.create_subscription(BatteryState, '/uav/battery', self._set('battery'), 10)
        self.create_subscription(WindState, '/uav/wind', self._set('wind'), 10)
        self.create_subscription(MissionStatus, '/uav/mission/status', self._set('status'), 10)
        self.create_subscription(
            MissionSupervisorDecision,
            '/uav/mission_supervisor/decision',
            self._set('decision'),
            10,
        )
        self.create_timer(0.25, self._publish)

    def _set(self, name):
        return lambda msg: setattr(self, name, msg)

    def _odom(self, msg: Odometry) -> None:
        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = FRAME
        transform.child_frame_id = 'base_link'
        position = msg.pose.pose.position
        transform.transform.translation.x = position.x
        transform.transform.translation.y = position.y
        transform.transform.translation.z = position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self.tf.sendTransform(transform)
        self.position = position
        previous = self.trail[-1].pose.position if self.trail else None
        if previous is None or math.dist(
            (previous.x, previous.y, previous.z), (position.x, position.y, position.z)
        ) > 0.5:
            pose = PoseStamped()
            pose.header.stamp = msg.header.stamp
            pose.header.frame_id = FRAME
            pose.pose = msg.pose.pose
            self.trail.append(pose)

    def _marker(self, namespace, index, kind, position, scale, colour, text='') -> Marker:
        marker = Marker()
        marker.header.frame_id = FRAME
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = index
        marker.type = kind
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
        marker.pose.orientation.w = 1.0
        marker.scale.x, marker.scale.y, marker.scale.z = scale
        marker.color.r, marker.color.g, marker.color.b = colour
        marker.color.a = 0.95
        marker.text = text
        return marker

    def _publish(self) -> None:
        if self.position is None:
            return
        path = Path()
        path.header.frame_id = FRAME
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = list(self.trail)
        self.path_pub.publish(path)

        disc = (6.0, 6.0, 0.1)
        markers = [
            self._marker('home', 0, Marker.CYLINDER, (0.0, 0.0, 0.05), disc, (0.2, 0.8, 0.3))
        ]
        for i, (_, north, east) in enumerate(self.alternates):
            markers.append(
                self._marker(
                    'alternate', i, Marker.CYLINDER, (east, north, 0.05), disc, (1.0, 0.6, 0.1)
                )
            )
        for i, (north, east) in enumerate(self.waypoints):
            markers.append(
                self._marker(
                    'waypoint', i, Marker.SPHERE, (east, north, self.altitude),
                    (2.0, 2.0, 2.0), (0.3, 0.5, 1.0),
                )
            )
        here = self.position
        phase = self.status.phase if self.status else ''
        recovering = phase not in ('IDLE', 'TAKEOFF', 'MISSION', 'HOLD', '')
        markers.append(
            self._marker(
                'vehicle', 0, Marker.SPHERE, (here.x, here.y, here.z), (3.0, 3.0, 1.2),
                (0.95, 0.3, 0.15) if recovering else (0.1, 0.4, 0.95),
            )
        )
        label = phase
        if self.battery is not None:
            label += f'\nSoC {100.0 * self.battery.soc:.0f}%'
        if self.decision is not None and math.isfinite(self.decision.probability_safe_return):
            label += f'  P_return {self.decision.probability_safe_return:.2f}'
        if self.wind is not None:
            label += f'\nwind {self.wind.speed:.1f} m/s'
        markers.append(
            self._marker(
                'status', 0, Marker.TEXT_VIEW_FACING, (here.x, here.y, here.z + 14.0),
                (0.0, 0.0, 8.0), (1.0, 1.0, 1.0), label,
            )
        )
        self.marker_pub.publish(MarkerArray(markers=markers))


def main(args=None) -> None:
    """Run the visualisation node."""
    run(FlightView, args)


if __name__ == '__main__':
    main()
