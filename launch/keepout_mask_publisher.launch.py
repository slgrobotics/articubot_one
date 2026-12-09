"""Launch the keep-in polygon adapter and its dedicated Nav2 mask servers."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_polygon = (
        Path(get_package_share_directory('articubot_one'))
        / 'robots/dragger/config/keepout_test_patrol_world.yaml'
    )
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    vector_server = 'keepout_vector_object_server'
    info_server = 'keepout_filter_info_server'
    mask_topic = 'keepout_filter_mask'
    map_frame = LaunchConfiguration('map_frame')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('polygon_file', default_value=str(default_polygon)),
        DeclareLaunchArgument('map_frame', default_value='map'),
        Node(
            package='nav2_map_server', executable='vector_object_server',
            name=vector_server, output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'map_topic': mask_topic,
                'global_frame_id': map_frame,
                'enforce_global_frame_id': True,
                'resolution': 0.05,
                'default_value': 100,
                'overlay_type': 0,
            }],
        ),
        Node(
            package='nav2_map_server', executable='costmap_filter_info_server',
            name=info_server, output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'type': 0,
                'filter_info_topic': 'keepout_costmap_filter_info',
                'mask_topic': mask_topic,
                'base': 0.0,
                'multiplier': 1.0,
            }],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='keepout_lifecycle_manager', output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                         'node_names': [vector_server, info_server]}],
        ),
        Node(
            package='articubot_one', executable='run_keepout_mask_publisher.py',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'map_frame': map_frame,
                         'polygon_file': LaunchConfiguration('polygon_file')}],
        ),
    ])
