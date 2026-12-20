#!/usr/bin/env python3

"""Launch the ROS 2-native risk-aware UAV simulation and optional RViz2 view."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration("config")
    rviz = LaunchConfiguration("rviz")
    default_config = PathJoinSubstitution(
        [FindPackageShare("uav_bringup"), "config", "ros2_simulation.yaml"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("uav_bringup"), "config", "sitl_navigation.rviz"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=default_config),
            DeclareLaunchArgument("rviz", default_value="false"),
            Node(
                package="uav_sim",
                executable="uav_sim",
                name="uav_sim",
                output="screen",
                parameters=[config],
            ),
            Node(
                package="uav_planner",
                executable="uav_planner",
                name="uav_planner",
                output="screen",
                parameters=[config],
            ),
            Node(
                package="uav_px4",
                executable="navigation_view",
                name="uav_navigation_view",
                output="screen",
                parameters=[config],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                condition=IfCondition(rviz),
                output="screen",
            ),
        ]
    )
