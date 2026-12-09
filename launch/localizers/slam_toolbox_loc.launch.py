"""
Launch the SLAM scan relay and SLAM Toolbox using robot-specific settings.
The drive or sensor launch supplies the odom-to-base transform.
"""

import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushROSNamespace
from launch_ros.substitutions import FindPackageShare
import yaml

from articubot_one.launch_utils.helpers import include_launch


def generate_launch_description():
    package_name = 'articubot_one'

    namespace = LaunchConfiguration('namespace', default='')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    robot_model = LaunchConfiguration('robot_model', default='')
    map_file = LaunchConfiguration('map', default='')

    slam_toolbox_params_file = PathJoinSubstitution([
        FindPackageShare(package_name), 'robots', robot_model, 'config', 'slam_toolbox_params.yaml'
    ])

    def _prepare_slam_params(context):
        """Route the robot's raw scan through the relay before starting SLAM."""
        base_params = slam_toolbox_params_file.perform(context)
        with open(base_params, encoding='utf-8') as params_file:
            params_content = yaml.safe_load(params_file)

        slam_params = params_content['slam_toolbox']['ros__parameters']
        raw_scan = slam_params.get('scan_topic', '/scan')
        slam_scan = 'scan_slam'
        slam_params['scan_topic'] = slam_scan
        map_val = map_file.perform(context)
        if map_val:
            slam_params['map_file_name'] = map_val

        inherited_namespace = context.launch_configurations.get('ros_namespace', '').strip('/')
        requested_namespace = namespace.perform(context)
        effective_namespace = (inherited_namespace or requested_namespace).strip('/')
        if effective_namespace:
            selector = f'/{effective_namespace}/slam_toolbox'
            params_content[selector] = params_content.pop('slam_toolbox')

        with tempfile.NamedTemporaryFile(
            mode='w', encoding='utf-8', delete=False,
            prefix='slam_toolbox_params_', suffix='.yaml'
        ) as merged_params:
            yaml.safe_dump(params_content, merged_params)

        actions = [
            Node(
                package=package_name,
                executable='run_slam_scan_relay.py',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'input_topic': raw_scan,
                    'output_topic': slam_scan,
                    'mapping_range_m': float(slam_params['max_laser_range']),
                }],
            ),
            include_launch(
                'slam_toolbox',
                ['launch', 'online_async_launch.py'],
                {
                    'use_sim_time': use_sim_time,
                    'slam_params_file': merged_params.name,
                },
            ),
        ]
        if requested_namespace and not inherited_namespace:
            return [GroupAction([PushROSNamespace(requested_namespace), *actions])]
        return actions

    slam_toolbox = OpaqueFunction(function=_prepare_slam_params)

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('robot_model', default_value=''),
        DeclareLaunchArgument('map', default_value='', description='Path to serialized map file for SLAM Toolbox (optional)'),

        LogInfo(msg=[
            '============ starting SLAM Toolbox LOCALIZER  namespace="', namespace,
            '"  use_sim_time=', use_sim_time,
            '  robot_model=', robot_model,
            '  map=', map_file
        ]),

        slam_toolbox,
    ])
