from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(ctx):
    def value(name):
        return LaunchConfiguration(name).perform(ctx)

    mode = value('mode')
    calibrated = value('calibrated') == 'true'
    urdf = Path(value('model'))
    if mode != 'bridge' and (not calibrated or urdf.name == 'reference.urdf'):
        raise ValueError('Mapping and navigation require measured extrinsics and calibrated:=true')
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf.read_text()}]),
        Node(package='fishbot_bringup', executable='bridge', output='screen',
             parameters=[{'navigation_calibrated': mode == 'navigation' and calibrated}],
             remappings=[('/nav/cmd_vel', '/cmd_vel')] if mode == 'navigation' else [])
    ]
    if mode != 'bridge':
        package = 'slam_toolbox' if mode == 'mapping' else 'nav2_bringup'
        launch = 'online_async_launch.py' if mode == 'mapping' else 'bringup_launch.py'
        cfg = Path(value('params'))
        if not cfg.is_file():
            raise ValueError('Provide calibrated ROS parameters with base_link and laser frames')
        args = {'use_sim_time': 'false'}
        if mode == 'mapping':
            args['slam_params_file'] = str(cfg)
        else:
            if not Path(value('map')).is_file():
                raise ValueError('Provide an existing map yaml')
            args.update(map=value('map'), params_file=str(cfg), use_composition='False', slam='False')
        path = Path(share(package)) / 'launch' / launch
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                                launch_arguments=args.items()))
    return actions


def generate_launch_description():
    ref = str(Path(share('fishbot_bringup')) / 'urdf' / 'reference.urdf')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='bridge', choices=['bridge', 'mapping', 'navigation']),
        DeclareLaunchArgument('model', default_value=ref),
        DeclareLaunchArgument('calibrated', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('params', default_value=''),
        DeclareLaunchArgument('map', default_value=''),
        OpaqueFunction(function=setup),
    ])
