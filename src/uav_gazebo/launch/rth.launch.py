"""
Closed-loop return-to-home simulation: Gazebo Harmonic + ROS 2, without PX4.

Example: ros2 launch uav_gazebo rth.launch.py scenario:=headwind_return gui:=true
"""

import copy
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml

BASELINES = ('fixed_battery', 'distance', 'deterministic_energy')
POLICIES = ('risk_aware', 'rl', *BASELINES)


def merge(base, override):
    """Return ``base`` with one level of per-section overrides applied."""
    result = copy.deepcopy(base)
    for section, values in (override or {}).items():
        result.setdefault(section, {}).update(values or {})
    return result


def load_scenario(share, scenario):
    """Load a scenario by name or by path, on top of the common defaults."""
    folder = Path(share) / 'config' / 'scenarios'
    path = Path(scenario).expanduser()
    if not path.is_file():
        path = folder / f'{scenario}.yaml'
    if not path.is_file():
        names = sorted(p.stem for p in folder.glob('*.yaml') if p.stem != 'common')
        raise RuntimeError(f'Unknown scenario {scenario!r}. Available: {", ".join(names)}')
    common = yaml.safe_load((folder / 'common.yaml').read_text())
    return path.stem, merge(common, yaml.safe_load(path.read_text()))


def render_world(share, config, rtf, lidar, camera):
    """Expand the world template with this scenario's battery and sensors."""
    template = Path(share) / 'worlds/rth_site.sdf.xacro'
    plant = config['plant']
    mappings = {
        'capacity_wh': plant['capacity_wh'],
        'health': plant['health'],
        'initial_soc': plant['initial_soc'],
        'lidar_noise_std': plant['lidar_noise_std'],
        'real_time_factor': rtf,
        'lidar': str(lidar).lower(),
        'camera': str(camera).lower(),
    }
    sites = str(config['planner'].get('alternate_sites', '')).split(';')
    if sites[0].strip():
        _, north, east = sites[0].split(':')
        mappings.update(has_alternate='true', alternate_north=north, alternate_east=east)
    document = xacro.process_file(
        str(template), mappings={k: str(v) for k, v in mappings.items()}
    )
    handle, name = tempfile.mkstemp(prefix='rth_site_', suffix='.sdf')
    with os.fdopen(handle, 'w') as stream:
        stream.write(document.toxml())
    return name


def bridge_arguments(lidar, camera):
    """Return the ros_gz_bridge topic list: ``[`` is Gazebo to ROS, ``]`` is ROS to Gazebo."""
    topics = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/uav/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/uav/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        '/uav/battery_raw@sensor_msgs/msg/BatteryState[gz.msgs.BatteryState',
        '/uav/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/uav/motors_enable@std_msgs/msg/Bool]gz.msgs.Boolean',
        '/uav/wind_truth@geometry_msgs/msg/Vector3]gz.msgs.Vector3d',
    ]
    if lidar:
        topics.append('/uav/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')
    if camera:
        topics.append('/uav/chase_camera@sensor_msgs/msg/Image[gz.msgs.Image')
    return topics


def launch_setup(context):
    """Build the process list once the launch arguments are known."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        value = argument(name).lower()
        if value not in ('true', 'false'):
            raise RuntimeError(f'{name} must be true or false, not {value!r}')
        return value == 'true'

    policy = argument('policy')
    if policy not in POLICIES:
        raise RuntimeError(f'Unknown policy {policy!r}. Available: {", ".join(POLICIES)}')
    share = get_package_share_directory('uav_gazebo')
    scenario, config = load_scenario(share, argument('scenario'))
    seed = int(argument('seed'))
    lidar, camera = flag('lidar'), flag('camera')
    world = render_world(share, config, float(argument('rtf')), lidar, camera)
    output_dir = argument('output_dir') or os.path.join(
        'results', 'gazebo', scenario, f'{policy}_seed{seed}'
    )

    capacity = float(config['plant']['capacity_wh'])
    planner = {**config['planner'], 'battery.capacity_wh': capacity}
    mission = config['mission_manager']
    use_sim_time = {'use_sim_time': True}

    def node(package, executable, name, *parameters, **kwargs):
        return Node(
            package=package, executable=executable, name=name, output='screen',
            parameters=[*parameters, use_sim_time], **kwargs,
        )

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world, '-v', '2']
        + ([] if flag('gui') else ['-s', '--headless-rendering']),
        output='screen',
    )
    recorder = node(
        'uav_sim', 'flight_recorder', 'flight_recorder',
        {
            'output_dir': output_dir, 'scenario': scenario, 'policy': policy, 'seed': seed,
            'max_duration_s': float(argument('max_duration_s')),
        },
    )
    actions = [
        LogInfo(msg=f'Scenario {scenario}, policy {policy}, seed {seed} -> {output_dir}'),
        gazebo,
        node(
            'ros_gz_bridge', 'parameter_bridge', 'gz_bridge',
            arguments=bridge_arguments(lidar, camera),
        ),
        node('uav_sim', 'wind_field', 'wind_field', config['wind_field'], {'seed': seed}),
        node(
            'uav_sim', 'battery_estimator', 'battery_estimator',
            config['battery_estimator'], {'capacity_wh': capacity, 'seed': seed},
        ),
        node(
            'uav_sim', 'mission_manager', 'mission_manager',
            mission, {'auto_start': flag('auto_start')},
        ),
        node(
            'uav_sim', 'flight_view', 'flight_view',
            {
                'waypoints_ne_m': mission['waypoints_ne_m'],
                'altitude_m': mission['altitude_m'],
                'alternate_sites': planner.get('alternate_sites', ''),
            },
        ),
        recorder,
    ]

    if policy == 'risk_aware':
        actions.append(
            node('uav_planner', 'uav_planner', 'uav_planner', planner, {'seed': seed})
        )
    elif policy in BASELINES:
        keys = ('battery.capacity_wh', 'battery.reserve_soc', 'energy.base_wh_per_m',
                'energy.airspeed_mps', 'energy.headwind_gain', 'energy.crosswind_gain',
                'energy.safety_factor')
        actions.append(
            node(
                'uav_planner', 'baseline_planner', 'uav_planner',
                config['baseline'], {k: planner[k] for k in keys}, {'policy': policy},
            )
        )
    else:
        actions.append(
            node('uav_reinflearning', 'uav_agent', 'uav_rl_agent', {'control': True})
        )
    if lidar:
        actions.append(
            node(
                'lidar_noise_adaptive_planner', 'noise_adaptive_node',
                'lidar_noise_adaptive_planner',
                {'nominal_speed_mps': mission['cruise_airspeed_mps']},
                remappings=[('/scan', '/uav/scan')],
            )
        )
    if flag('rviz'):
        actions.append(
            node(
                'rviz2', 'rviz2', 'rviz2',
                arguments=['-d', os.path.join(share, 'config', 'gazebo_rth.rviz')],
            )
        )

    # The recorder exits when the flight is over; losing Gazebo ends the run too.
    for process, reason in ((recorder, 'flight finished'), (gazebo, 'Gazebo exited')):
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=process, on_exit=[EmitEvent(event=Shutdown(reason=reason))]
                )
            )
        )
    actions.append(
        RegisterEventHandler(
            OnProcessExit(target_action=gazebo, on_exit=lambda *_: _remove(world))
        )
    )
    return actions


def _remove(path):
    Path(path).unlink(missing_ok=True)


def generate_launch_description():
    """Declare the launch arguments."""
    arguments = {
        'scenario': ('headwind_return', 'Scenario name in config/scenarios or a YAML path'),
        'policy': ('risk_aware', 'Decision source: ' + ', '.join(POLICIES)),
        'seed': ('7', 'Seed for wind, battery gauge noise and Monte Carlo sampling'),
        'gui': ('false', 'Open the Gazebo window'),
        'rviz': ('false', 'Open RViz2'),
        'lidar': ('false', 'Simulate the lidar and adapt speed to its noise'),
        'camera': ('false', 'Publish the chase camera on /uav/chase_camera'),
        'auto_start': ('true', 'Take off at once; otherwise call /uav/mission/start'),
        'rtf': ('1.0', 'Target real-time factor; 0 runs as fast as possible'),
        'max_duration_s': ('600.0', 'Stop recording after this much simulated time'),
        'output_dir': ('', 'Result folder; default results/gazebo/<scenario>/<policy>_seed<n>'),
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, (default, text) in arguments.items()
        ]
        + [OpaqueFunction(function=launch_setup)]
    )
