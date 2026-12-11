"""Launch shared SLAM with the selected robot's parameter file."""

from articubot_one.launch_utils.helpers import include_launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Select the robot configuration and forward the SLAM launch arguments."""
    robot_model = LaunchConfiguration('robot_model')
    slam_params_file = PathJoinSubstitution([
        FindPackageShare('articubot_one'), 'robots', robot_model, 'config',
        'slam_toolbox_params.yaml',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('robot_model', default_value=''),
        DeclareLaunchArgument('map', default_value='', description='Optional serialized pose graph'),
        include_launch(
            'outdoors_loc_nav',
            ['launch', 'slam.launch.py'],
            {
                'namespace': LaunchConfiguration('namespace'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'map': LaunchConfiguration('map'),
                'slam_params_file': slam_params_file,
            },
        ),
    ])
