"""Opt-in camera-centric 6-DoF SLAM; does not send flight commands."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    """Build read-only Gazebo bridges and independent SLAM nodes."""
    def value(name):
        return LaunchConfiguration(name).perform(context)

    # Explicit acknowledgement: remapping a frame ID does not register depth.
    if value("registered_rgbd").lower() != "true":
        raise RuntimeError(
            "Verify RGB/depth pixel alignment and calibration first; "
            "then pass registered_rgbd:=true."
        )
    database = Path(value("database_path")).expanduser().resolve()
    if database.exists():
        raise RuntimeError("Choose a fresh database_path for each mapping run.")
    database.parent.mkdir(parents=True, exist_ok=True)
    inputs = [
        ("gz_rgb", "/uav/slam/rgb/image", "sensor_msgs/msg/Image", "gz.msgs.Image"),
        ("gz_depth", "/uav/slam/depth/image", "sensor_msgs/msg/Image", "gz.msgs.Image"),
        ("gz_info", "/uav/slam/rgb/camera_info", "sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo"),
        ("gz_clock", "/clock", "rosgraph_msgs/msg/Clock", "gz.msgs.Clock"),
    ]
    if any(not value(name).startswith("/") for name, *_ in inputs):
        raise RuntimeError("Supply absolute Gazebo topic names discovered with gz topic -l.")
    if len({value(name) for name, *_ in inputs}) != len(inputs):
        raise RuntimeError("Gazebo input topics must be distinct.")
    nodes = []
    for name, topic, ros_type, gz_type in inputs:
        source = value(name)
        params = {} if name == "gz_clock" else {
            "override_frame_id": "slam_camera_optical"
        }
        nodes.append(Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="bridge_" + name,
            arguments=[source + "@" + ros_type + "[" + gz_type],
            remappings=[(source, topic)],
            parameters=[params],
            output="screen",
        ))
    nodes.append(Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--roll", "-1.57079632679", "--pitch", "0", "--yaw", "-1.57079632679",
            "--frame-id", "slam_camera_body",
            "--child-frame-id", "slam_camera_optical",
        ],
        output="screen",
    ))
    # The body origin is the camera center, NOT the aircraft or PX4 home.
    common = {
        "use_sim_time": True,
        "frame_id": "slam_camera_body",
        "approx_sync": True,
        "approx_sync_max_interval": 0.03,
        "qos_image": 2,
        "qos_camera_info": 2,
        "Reg/Force3DoF": "false",
    }
    remaps = [
        ("rgb/image", "/uav/slam/rgb/image"),
        ("depth/image", "/uav/slam/depth/image"),
        ("rgb/camera_info", "/uav/slam/rgb/camera_info"),
        ("odom", "/uav/slam/odom"),
        ("odom_info", "/uav/slam/odom_info"),
    ]
    nodes.extend([
        Node(
            package="rtabmap_odom", executable="rgbd_odometry",
            namespace="uav/slam", name="rgbd_odometry",
            parameters=[common, {
                "odom_frame_id": "slam_odom",
                "publish_tf": True,
                # The synthetic inspection corridor is better conditioned frame-to-frame
                # than with the default frame-to-map registration at CI resolution.
                "Odom/Strategy": 1,
                "Vis/MinInliers": 5,
                "Vis/MaxFeatures": 400,
                "Odom/GuessMotion": True,
            }],
            remappings=remaps, output="screen",
        ),
        Node(
            package="rtabmap_slam", executable="rtabmap",
            namespace="uav/slam", name="rtabmap",
            parameters=[common, {
                "map_frame_id": "slam_map",
                "subscribe_rgb": True,
                "subscribe_depth": True,
                "subscribe_odom_info": True,
                "publish_tf": True,
                "database_path": str(database),
                "Grid/3D": "true",
                "Grid/CellSize": value("grid_cell_size"),
                "Grid/RayTracing": "true",
            }],
            remappings=remaps, output="screen",
        ),
    ])
    if value("rviz").lower() == "true":
        profile = value("rviz_profile")
        if profile not in ("rgbd_slam", "rgbd_flight"):
            raise RuntimeError("Unknown RViz profile")
        nodes.append(Node(
            package="rviz2", executable="rviz2",
            arguments=["-d", str(Path(__file__).resolve().parents[1] / "config" / (profile + ".rviz"))],
            parameters=[{"use_sim_time": True}], output="screen",
        ))
    return nodes


def generate_launch_description():
    """Require the actual topics and an unused evidence database."""
    return LaunchDescription([
        DeclareLaunchArgument("gz_rgb"),
        DeclareLaunchArgument("gz_depth"),
        DeclareLaunchArgument("gz_info"),
        DeclareLaunchArgument("gz_clock", default_value="/clock"),
        DeclareLaunchArgument("registered_rgbd", default_value="false"),
        DeclareLaunchArgument("database_path"),
        DeclareLaunchArgument("grid_cell_size", default_value="0.1"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("rviz_profile", default_value="rgbd_slam"),
        OpaqueFunction(function=setup),
    ])
