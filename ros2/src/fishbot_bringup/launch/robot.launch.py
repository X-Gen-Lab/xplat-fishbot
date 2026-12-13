import os
from pathlib import Path
from xml.etree import ElementTree
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, launch_file, **arguments):
    path = Path(share(package)) / 'launch' / launch_file
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments={'use_sim_time': 'false', **arguments}.items())


def virtual_navigation():
    # Use the installed Humble plugins and lifecycle list, with virtual model limits.
    from nav2_common.launch import RewrittenYaml
    params = Path(share('nav2_bringup')) / 'params/nav2_params.yaml'
    # Humble's default 20 ms action RPC budget is shorter than one
    # FollowPath tick (20 Hz). Allow two ticks for child cancellation. The
    # bridge sends revoke independently before waiting for any action RPC.
    overrides = {'default_server_timeout': '100', 'max_vel_x': '0.10', 'max_speed_xy': '0.10', 'max_vel_theta': '0.60',
                 'xy_goal_tolerance': '0.12', 'required_movement_radius': '0.08',
                 'trans_stopped_velocity': '0.02', 'robot_radius': '0.26',
                 'base_frame_id': 'base_link', 'robot_base_frame': 'base_link'}
    adjusted = RewrittenYaml(source_file=str(params), param_rewrites=overrides, convert_types=True)
    return include('nav2_bringup', 'navigation_launch.py', params_file=adjusted, use_sim_time='true',
                   autostart='True', use_composition='False')


def setup(ctx):
    def value(name):
        return LaunchConfiguration(name).perform(ctx)

    mode = value('mode')
    calibrated = value('calibrated') == 'true'
    sim = mode == 'simulation'
    stack = value('stack')
    base = Path(share('fishbot_bringup'))
    if not sim and (stack != 'standalone' or value('mecanum') != 'false'):
        raise ValueError('stack and mecanum are simulation-only')
    if mode == 'diagnostics':
        return [Node(package='fishbot_bringup', executable='diagnostics')]
    remaps = []
    if sim:
        if (os.environ.get('ROS_LOCALHOST_ONLY') != '1'
                or not 1 <= int(os.environ.get('ROS_DOMAIN_ID', '0')) <= 101):
            raise ValueError('Use a separate local ROS domain (1..101) with ROS_LOCALHOST_ONLY=1')
        if calibrated or any(value(k) for k in ('model', 'map', 'params')):
            raise ValueError('Simulation never accepts physical model or calibration arguments')
        urdf = base / 'urdf/simulation.urdf'
        remaps = [(f'/fishbot/{key}', f'/sim/fishbot/{key}')
                  for key in ('status', 'permit', 'drive', 'enable')]
    else:
        urdf = Path(value('model')) if value('model') else base / 'urdf/reference.urdf'
    if mode in ('mapping', 'navigation'):
        model = ElementTree.parse(urdf).getroot()
        if (not calibrated or not value('model') or urdf.name in ('reference.urdf', 'simulation.urdf')
                or model.get('name') in ('fishbot_v3_reference', 'fishbot_v3_simulation',
                                         'fishbot_v4_reference', 'fishbot_v4_simulation')):
            raise ValueError('Mapping and navigation require measured extrinsics and calibrated:=true')
    nav = mode == 'navigation' or stack == 'navigation'
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf.read_text(), 'use_sim_time': sim}]),
        Node(package='fishbot_bringup', executable='diagnostics', remappings=remaps,
             parameters=[{'use_sim_time': sim}]),
        Node(package='fishbot_bringup', executable='bridge', output='screen',
             parameters=[{'navigation_calibrated': nav, 'use_sim_time': sim}],
             remappings=remaps + ([('/nav/cmd_vel', '/cmd_vel')] if nav else []))
    ]
    if sim:
        if nav:
            # Provision loopback discovery queues before launching any participants.
            actions.insert(0, SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                                                     str(base / 'config/virtual_dds.xml')))
        actions.append(Node(package='fishbot_bringup', executable='simulator', output='screen',
                            parameters=[{'mecanum': value('mecanum') == 'true',
                                         'wait_for_bridge': nav}]))
        if stack != 'standalone':
            actions.append(Node(package='fishbot_bringup', executable='virtual_slam',
                                name='slam_toolbox', output='screen',
                                parameters=[str(base / 'config/virtual_slam.yaml'),
                                            {'use_sim_time': True}]))
        if nav:
            actions.append(virtual_navigation())
    elif mode != 'bridge':
        cfg = Path(value('params'))
        if not cfg.is_file():
            raise ValueError('Provide calibrated ROS parameters with base_link and laser frames')
        if mode == 'mapping':
            actions.append(include('slam_toolbox', 'online_async_launch.py', slam_params_file=str(cfg)))
        else:
            if not Path(value('map')).is_file():
                raise ValueError('Provide an existing map yaml')
            actions.append(include('nav2_bringup', 'bringup_launch.py', map=value('map'),
                                   params_file=str(cfg), use_composition='False', slam='False'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='bridge',
                              choices=['bridge', 'simulation', 'mapping', 'navigation', 'diagnostics']),
        DeclareLaunchArgument('stack', default_value='standalone',
                              choices=['standalone', 'mapping', 'navigation']),
        DeclareLaunchArgument('mecanum', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('model', default_value=''),
        DeclareLaunchArgument('calibrated', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('params', default_value=''),
        DeclareLaunchArgument('map', default_value=''),
        OpaqueFunction(function=setup),
    ])
