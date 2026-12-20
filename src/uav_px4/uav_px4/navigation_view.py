"""Read-only RViz navigation telemetry for PX4 SITL."""

import math
from collections import deque

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from visualization_msgs.msg import Marker

from uav_interfaces.msg import MissionSupervisorDecision, UavState

FRAME = 'sitl_home_enu'


def to_enu(north, east, up):
    """Convert the research north/east/up coordinates to right-handed ENU."""
    return east, north, up


class NavigationView(Node):
    """
    Publish actual telemetry trail and selected horizontal destination.

    The node never publishes PX4 commands or controls the vehicle.
    """

    def __init__(self):
        super().__init__('uav_navigation_view')
        self.declare_parameter('max_path_points', 3000)
        self.declare_parameter('frame_id', FRAME)
        self.declare_parameter('accepted_sources', ['px4_sitl', 'ros2_sim'])
        limit = int(self.get_parameter('max_path_points').value)
        if limit < 1:
            raise ValueError('max_path_points must be positive')
        self.path = deque(maxlen=limit)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.accepted_sources = set(self.get_parameter('accepted_sources').value)
        self.path_pub = self.create_publisher(Path, '/uav/navigation/trail', 10)
        self.home_pub = self.create_publisher(Marker, '/uav/navigation/home', 10)
        self.goal_pub = self.create_publisher(Marker, '/uav/navigation/destination', 10)
        self.create_subscription(UavState, '/uav/state', self._state, 10)
        self.create_subscription(
            MissionSupervisorDecision, '/uav/mission_supervisor/decision', self._decision, 10
        )
        self.latest_state = None
        self.latest_decision = None
        self.create_timer(0.5, self._publish)

    def _state(self, msg):
        if msg.source not in self.accepted_sources or not all(
            math.isfinite(v) for v in (msg.x, msg.y, msg.z)
        ):
            return
        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self.frame_id
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = to_enu(
            msg.x, msg.y, msg.z
        )
        # Position-only trail: identity is not an attitude measurement.
        pose.pose.orientation.w = 1.0
        self.path.append(pose)
        self.latest_state = pose

    def _decision(self, msg):
        self.latest_decision = msg

    def _marker(self, marker_id, north, east, label, color):
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = label
        marker.id = marker_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        x, y, z = to_enu(north, east, 0.0)
        marker.pose.position = Point(x=x, y=y, z=z)
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 2.0
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        return marker

    def _publish(self):
        if self.latest_state is None:
            return
        path = Path()
        path.header = self.latest_state.header
        path.poses = list(self.path)
        self.path_pub.publish(path)
        self.home_pub.publish(self._marker(0, 0.0, 0.0, 'home', (0.2, 0.9, 0.3)))
        decision = self.latest_decision
        goal = self._marker(1, 0.0, 0.0, 'destination_xy', (1.0, 0.5, 0.1))
        if decision is not None and decision.has_destination and all(
            math.isfinite(v) for v in (decision.destination_x, decision.destination_y)
        ):
            x, y, z = to_enu(decision.destination_x, decision.destination_y, 0.0)
            goal.pose.position = Point(x=x, y=y, z=z)
        else:
            goal.action = Marker.DELETE
        self.goal_pub.publish(goal)


def main(args=None):
    """Run the read-only navigation visualization node."""
    rclpy.init(args=args)
    node = NavigationView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
