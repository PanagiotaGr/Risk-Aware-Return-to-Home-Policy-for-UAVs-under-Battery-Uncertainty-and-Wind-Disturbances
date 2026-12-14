#!/usr/bin/env python3
"""Read-only geometric preview. No PX4 command or setpoint publishers."""

import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String

from risk_rth.planning.voxel_reference import VoxelMap, astar


class PathPreview(Node):
    def __init__(self):
        super().__init__("path_preview")
        self.declare_parameter("resolution_m", 0.1)
        self.declare_parameter("clearance_cells", 1)
        self.declare_parameter("map_frame", "slam_map")
        self.declare_parameter("start_cell", [0, 0, 0])
        self.declare_parameter("goal_cell", [0, 0, 0])
        self.declare_parameter("enable_preview", False)
        self.resolution = self.get_parameter("resolution_m").value
        self.clearance = self.get_parameter("clearance_cells").value
        self.frame = self.get_parameter("map_frame").value
        self.start = tuple(self.get_parameter("start_cell").value)
        self.goal = tuple(self.get_parameter("goal_cell").value)
        if not math.isfinite(self.resolution) or not 0.02 <= self.resolution <= 1:
            raise ValueError("invalid resolution")
        if not 0 <= self.clearance <= 3 or len(self.start) != 3 or len(self.goal) != 3:
            raise ValueError("invalid preview bounds")
        self.path_pub = self.create_publisher(Path, "/uav/mapping/reference_path", 1)
        self.status_pub = self.create_publisher(String, "/uav/mapping/preview_status", 10)
        self.create_subscription(PointCloud2, "/uav/mapping/known_free", self.receive, 1)
        self.last = None
        self.create_timer(0.5, self.expire)

    def publish(self, route, reason, free_count=0):
        result = Path()
        result.header.frame_id = self.frame
        result.header.stamp = self.get_clock().now().to_msg()
        if route:
            for voxel in route:
                pose = PoseStamped()
                pose.header = result.header
                point = pose.pose.position
                point.x, point.y, point.z = [(i + 0.5) * self.resolution for i in voxel]
                pose.pose.orientation.w = 1.0
                result.poses.append(pose)
        self.path_pub.publish(result)
        status = String()
        status.data = json.dumps(
            dict(reason=reason, known_free_cells=free_count, path_cells=len(result.poses),
                 scope="geometric map preview only; not flight command")
        )
        self.status_pub.publish(status)

    def receive(self, msg):
        self.last = time.monotonic()
        if not self.get_parameter("enable_preview").value or self.start == self.goal:
            self.publish(None, "explicit distinct endpoints and enable_preview required")
            return
        if msg.header.frame_id != self.frame or msg.width * msg.height > 250000:
            self.publish(None, "map rejected")
            return
        free = set()
        for row in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            coords = [float(row[name]) for name in ("x", "y", "z")]
            if not all(math.isfinite(v) for v in coords):
                continue
            cell = tuple(math.floor(v / self.resolution) for v in coords)
            if any(abs(v / self.resolution - i - 0.5) > 0.01 for v, i in zip(coords, cell)):
                self.publish(None, "voxel alignment mismatch")
                return
            free.add(cell)
        grid = VoxelMap(frozenset(free), self.resolution).with_clearance(self.clearance)
        route = astar(grid, self.start, self.goal)
        self.publish(route, "reference_path" if route else "no known-free path", len(grid.free))

    def expire(self):
        if self.last is not None and time.monotonic() - self.last > 3:
            self.last = None
            self.publish(None, "map stream expired")


def main():
    rclpy.init()
    node = PathPreview()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
