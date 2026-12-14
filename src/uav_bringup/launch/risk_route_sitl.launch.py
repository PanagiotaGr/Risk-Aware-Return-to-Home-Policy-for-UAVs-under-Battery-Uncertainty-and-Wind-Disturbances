"""Dedicated route experiment, without the legacy scenario or command executor."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    prefix = "/uav_route_sitl"
    px4_topics = [
        "/fmu/out/vehicle_local_position_v1", "/fmu/out/vehicle_status_v1",
        "/fmu/out/battery_status_v1", "/fmu/out/wind",
    ]
    return LaunchDescription([
        DeclareLaunchArgument("research_config"),
        DeclareLaunchArgument("route_config"),
        Node(
            package="uav_px4", executable="telemetry_adapter", name="uav_px4_telemetry",
            parameters=[LaunchConfiguration("research_config")],
            remappings=[(topic, prefix + topic) for topic in px4_topics], output="screen",
        ),
        Node(
            package="uav_planner", executable="uav_planner", name="uav_planner",
            parameters=[LaunchConfiguration("research_config")], output="screen",
        ),
        Node(
            package="uav_px4", executable="risk_route_sitl", name="risk_route_sitl",
            parameters=[LaunchConfiguration("route_config")], output="screen",
        ),
    ])
