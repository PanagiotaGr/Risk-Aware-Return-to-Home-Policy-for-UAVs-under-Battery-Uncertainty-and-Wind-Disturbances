#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("uav_bringup"), "config", "high_risk.yaml"]
    )

    config_arg = DeclareLaunchArgument("config", default_value=default_config)
    start_agent_arg = DeclareLaunchArgument("start_agent", default_value="false")
    scenario_arg = DeclareLaunchArgument("start_scenario", default_value="true")
    execute_arg = DeclareLaunchArgument("execute_commands", default_value="true")
    config = LaunchConfiguration("config")
    rviz_arg = DeclareLaunchArgument("rviz", default_value="false")
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("uav_bringup"), "config", "sitl_navigation.rviz"]
    )

    return LaunchDescription(
        [
            config_arg,
            start_agent_arg,
            scenario_arg,
            execute_arg,
            rviz_arg,
            DeclareLaunchArgument("record_evidence", default_value="false"),
            DeclareLaunchArgument("evidence_dir", default_value=""),
            Node(
                package="uav_px4",
                executable="evidence_recorder",
                parameters=[{"evidence_dir": ParameterValue(
                    LaunchConfiguration("evidence_dir"), value_type=str
                )}],
                condition=IfCondition(LaunchConfiguration("record_evidence")),
                output="screen",
            ),
            Node(
                package="uav_px4",
                executable="navigation_view",
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                condition=IfCondition(LaunchConfiguration("rviz")),
                output="screen",
            ),
            ExecuteProcess(
                cmd=["MicroXRCEAgent", "udp4", "-p", "8888"],
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_agent")),
            ),
            Node(
                package="uav_px4",
                executable="telemetry_adapter",
                name="uav_px4_telemetry",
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
                executable="mission_executor",
                name="uav_px4_executor",
                output="screen",
                parameters=[
                    config,
                    {
                        "execute_commands": ParameterValue(
                            LaunchConfiguration("execute_commands"),
                            value_type=bool,
                        )
                    },
                ],
            ),
            Node(
                package="uav_px4",
                executable="deterministic_scenario",
                name="uav_px4_scenario",
                output="screen",
                parameters=[config],
                condition=IfCondition(LaunchConfiguration("start_scenario")),
            ),
        ]
    )
