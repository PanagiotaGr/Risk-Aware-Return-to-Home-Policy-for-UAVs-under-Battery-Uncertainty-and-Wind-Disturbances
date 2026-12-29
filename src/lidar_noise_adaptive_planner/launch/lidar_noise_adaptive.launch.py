from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='lidar_noise_adaptive_planner',
            executable='noise_adaptive_node',
            name='lidar_noise_adaptive_planner',
            output='screen',
            # Leave target_node_name empty unless a Nav2 controller is running.
            parameters=[{'target_node_name': ''}],
        )
    ])
