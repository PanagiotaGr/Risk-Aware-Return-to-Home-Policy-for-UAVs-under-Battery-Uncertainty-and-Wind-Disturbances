"""
PX4 x500 return-to-home flight in the valley world.

Example: ros2 launch uav_bringup px4_rth.launch.py px4_dir:=~/PX4-Autopilot gui:=true
"""

import os
from pathlib import Path
import shutil
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

BASELINES = ('fixed_battery', 'distance', 'deterministic_energy')


def launch_setup(context):
    """Generate the world and start Gazebo, PX4, the DDS agent and the ROS nodes."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return argument(name).lower() == 'true'

    share = Path(get_package_share_directory('uav_bringup'))
    payload = yaml.safe_load((share / 'config/px4_x500.yaml').read_text())
    scenario, policy, seed = argument('scenario'), argument('policy'), int(argument('seed'))
    if scenario not in payload['scenarios']:
        raise RuntimeError(f'Unknown scenario {scenario!r}: {", ".join(payload["scenarios"])}')
    if policy not in ('risk_aware', *BASELINES):
        raise RuntimeError(f'Unknown policy {policy!r}')
    config = {
        section: {**values, **payload['scenarios'][scenario].get(section, {})}
        for section, values in payload['common'].items()
    }

    px4_dir = Path(argument('px4_dir')).expanduser()
    build = px4_dir / 'build/px4_sitl_default'
    if not (build / 'bin/px4').is_file():
        raise RuntimeError(f'{build}/bin/px4 not found. Build PX4 SITL or set px4_dir:=...')
    agent = shutil.which(os.path.expanduser(argument('agent')))
    if agent is None:
        raise RuntimeError('MicroXRCEAgent not found. Put it on PATH or set agent:=...')

    sys.path.insert(0, os.path.join(get_package_prefix('uav_gazebo'), 'lib', 'uav_gazebo'))
    from generate_valley import ensure
    from valley_world import world_sdf

    plant = config['plant']
    scene = ensure(Path(argument('scene_dir')).expanduser())
    run_dir = Path(tempfile.mkdtemp(prefix='px4_rth_'))
    world = run_dir / 'valley.sdf'
    world.write_text(
        world_sdf(scene, plant['capacity_wh'], plant['health'], plant['initial_soc'],
                  float(argument('rtf')), camera=flag('camera'))
    )
    (run_dir / 'px4').mkdir()
    resources = os.pathsep.join(
        filter(None, [str(px4_dir / 'Tools/simulation/gz/models'),
                      os.environ.get('GZ_SIM_RESOURCE_PATH')])
    )
    output_dir = argument('output_dir') or f'results/px4/{scenario}/{policy}_seed{seed}'
    use_sim_time = {'use_sim_time': True}
    mission, planner = config['mission_manager'], config['planner']
    capacity = {'battery.capacity_wh': plant['capacity_wh']}

    def node(package, executable, name, *parameters, **kwargs):
        return Node(package=package, executable=executable, name=name, output='screen',
                    parameters=[*parameters, use_sim_time], **kwargs)

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', str(world), '-v', '1']
        + ([] if flag('gui') else ['-s', '--headless-rendering']),
        additional_env={'GZ_SIM_RESOURCE_PATH': resources}, output='screen',
    )
    px4 = ExecuteProcess(
        cmd=[str(build / 'bin/px4'), '-d', '-w', str(run_dir / 'px4'), str(build / 'etc')],
        additional_env={
            'PX4_SYS_AUTOSTART': '4001', 'PX4_SIM_MODEL': 'gz_x500',
            'PX4_GZ_WORLD': 'valley', 'PX4_GZ_MODEL_NAME': 'x500_0', 'PX4_GZ_STANDALONE': '1',
            # No radio is attached, and the DDS clock follows simulated time.
            'PX4_PARAM_COM_RC_IN_MODE': '4', 'PX4_PARAM_UXRCE_DDS_SYNCT': '0',
        },
        output='screen',
    )
    recorder = node(
        'uav_sim', 'flight_recorder', 'flight_recorder',
        {'output_dir': output_dir, 'scenario': scenario, 'policy': policy, 'seed': seed},
    )
    topics = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/uav/battery_raw@sensor_msgs/msg/BatteryState[gz.msgs.BatteryState',
        '/uav/wind_truth@geometry_msgs/msg/Vector3]gz.msgs.Vector3d',
    ]
    if flag('camera'):
        topics.append('/film_camera@sensor_msgs/msg/Image[gz.msgs.Image')
    actions = [
        gazebo,
        px4,
        ExecuteProcess(cmd=[agent, 'udp4', '-p', '8888', '-v', '3'], output='log'),
        node('ros_gz_bridge', 'parameter_bridge', 'gz_bridge', arguments=topics),
        node('uav_sim', 'wind_field', 'wind_field', config['wind_field'], {'seed': seed}),
        node('uav_sim', 'battery_estimator', 'battery_estimator', config['battery_estimator'],
             {'capacity_wh': plant['capacity_wh'], 'seed': seed}),
        Node(package='uav_px4', executable='ground_station', output='screen'),
        node('uav_px4', 'offboard_mission', 'mission_manager', mission),
        recorder,
    ]
    if policy == 'risk_aware':
        actions.append(node('uav_planner', 'uav_planner', 'uav_planner', planner, capacity,
                            {'seed': seed}))
    else:
        shared = {k: v for k, v in planner.items()
                  if k.startswith('energy.') or k == 'battery.reserve_soc'}
        actions.append(node('uav_planner', 'baseline_planner', 'uav_planner',
                            config['baseline'], shared, capacity, {'policy': policy}))
    for process, reason in ((recorder, 'flight finished'), (gazebo, 'Gazebo exited'),
                            (px4, 'PX4 exited')):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=process, on_exit=[EmitEvent(event=Shutdown(reason=reason))])))
    return actions


def generate_launch_description():
    """Declare the launch arguments."""
    arguments = {
        'scenario': ('headwind_return', 'Scenario in config/px4_x500.yaml'),
        'policy': ('risk_aware', 'risk_aware, ' + ', '.join(BASELINES)),
        'seed': ('7', 'Seed for wind, gauge noise and Monte Carlo sampling'),
        'px4_dir': (os.environ.get('PX4_DIR', '~/PX4-Autopilot'), 'Built PX4 v1.17 tree'),
        'agent': ('MicroXRCEAgent', 'Micro XRCE-DDS Agent executable'),
        'scene_dir': ('~/.cache/uav_rth/valley', 'Where the generated scene is kept'),
        'gui': ('false', 'Open the Gazebo window'),
        'camera': ('false', 'Render the film camera on /film_camera'),
        'rtf': ('1.0', 'Target real-time factor'),
        'output_dir': ('', 'Result folder'),
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d)
         for k, (v, d) in arguments.items()] + [OpaqueFunction(function=launch_setup)]
    )
