"""Preview the observed map, independently of flight control."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="uav_mapping_preview", executable="free_voxel_exporter", output="screen",
             parameters=[{"use_sim_time": True}]),
        Node(package="uav_mapping_preview", executable="path_preview.py", output="screen",
             parameters=[{"use_sim_time": True, "enable_preview": False}]),
    ])
