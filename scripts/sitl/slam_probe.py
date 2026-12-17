#!/usr/bin/env python3
"""Verify actual Gazebo/ROS camera, visual odometry and SLAM cloud messages."""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


class Probe(Node):
    def __init__(self, scope="fixture"):
        super().__init__("slam_lab_probe")
        self.counts = dict(rgb=0, depth=0, info=0, odom=0, cloud=0)
        self.dimensions = {}
        self.positions = []
        self.max_cloud_points = 0
        self.airborne_receipt = None
        self.airborne_positions = []
        self.airborne_cloud_points = 0
        self.require_airborne = scope == "px4_camera"
        if self.require_airborne:
            from uav_interfaces.msg import UavState

            self.create_subscription(UavState, "/uav/state", self.flight_state, 10)
        self.create_subscription(
            Image, "/uav/slam/rgb/image", lambda m: self.image("rgb", m), qos_profile_sensor_data
        )
        self.create_subscription(
            Image,
            "/uav/slam/depth/image",
            lambda m: self.image("depth", m),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo, "/uav/slam/rgb/camera_info", self.info, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, "/uav/slam/odom", self.odom, qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, "/uav/slam/cloud_map", self.cloud, qos_profile_sensor_data
        )

    def flight_state(self, message):
        if (
            message.source == "px4_sitl"
            and message.armed
            and math.isfinite(message.z)
            and message.z >= 2.0
        ):
            self.airborne_receipt = time.monotonic()
        else:
            self.airborne_receipt = None

    def airborne(self):
        return (
            self.airborne_receipt is not None
            and time.monotonic() - self.airborne_receipt <= 0.5
        )

    def image(self, kind, message):
        if message.width and message.height and message.data:
            self.counts[kind] += 1
            self.dimensions[kind] = [message.width, message.height]

    def info(self, message):
        if message.width and message.height and message.k[0] > 0 and message.k[4] > 0:
            self.counts["info"] += 1
            self.dimensions["info"] = [message.width, message.height]

    def odom(self, message):
        position = message.pose.pose.position
        values = (position.x, position.y, position.z)
        if all(math.isfinite(x) for x in values):
            self.counts["odom"] += 1
            self.positions.append(values)
            if self.airborne():
                self.airborne_positions.append(values)

    def cloud(self, message):
        points = message.width * message.height
        if message.data and points:
            self.counts["cloud"] += 1
            self.max_cloud_points = max(self.max_cloud_points, points)
            if self.airborne():
                self.airborne_cloud_points = max(self.airborne_cloud_points, points)

    def result(self):
        motion = (
            max((math.dist(self.positions[0], p) for p in self.positions), default=0.0)
            if self.positions
            else 0.0
        )
        dimensions_match = (
            len(self.dimensions) == 3 and len({tuple(v) for v in self.dimensions.values()}) == 1
        )
        passed = (
            dimensions_match
            and min(self.counts["rgb"], self.counts["depth"]) >= 10
            and self.counts["info"] >= 1
            and self.counts["odom"] >= 5
            and motion >= 0.05
            and self.max_cloud_points >= 100
        )
        airborne_motion = (
            max(
                (math.dist(self.airborne_positions[0], p) for p in self.airborne_positions),
                default=0.0,
            )
            if self.airborne_positions
            else 0.0
        )
        if self.require_airborne:
            passed = (
                passed
                and len(self.airborne_positions) >= 5
                and airborne_motion >= 0.05
                and self.airborne_cloud_points >= 100
            )
        return dict(
            passed=passed,
            airborne_required=self.require_airborne,
            airborne_odometry_samples=len(self.airborne_positions),
            airborne_odometry_displacement_m=airborne_motion,
            airborne_max_cloud_points=self.airborne_cloud_points,
            counts=self.counts,
            dimensions=self.dimensions,
            odometry_displacement_m=motion,
            max_cloud_points=self.max_cloud_points,
            evidence_scope="moving camera fixture; not PX4 flight or SLAM accuracy",
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--seconds", type=float, default=65.0)
    parser.add_argument("--ready-file", type=Path)
    parser.add_argument("--scope", choices=("fixture", "px4_camera"), default="fixture")
    args = parser.parse_args()
    rclpy.init()
    probe = Probe(args.scope)
    try:
        until = time.monotonic() + args.seconds
        while rclpy.ok() and time.monotonic() < until:
            rclpy.spin_once(probe, timeout_sec=0.2)
            if (
                args.ready_file is not None
                and not args.ready_file.exists()
                and min(probe.counts["rgb"], probe.counts["depth"]) >= 2
                and probe.counts["info"] >= 1
                and probe.counts["odom"] >= 2
            ):
                args.ready_file.write_text("camera and odometry received\n")
        result = probe.result()
        if args.scope == "px4_camera":
            result["evidence_scope"] = (
                "PX4 airborne receipt-gated perception smoke; not synchronized pose accuracy or guided flight"
            )
        args.output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
        return 0 if result["passed"] else 1
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
