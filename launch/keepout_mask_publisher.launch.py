"""Publish a Nav2 keepout mask from a configured keep-in polygon.

Build and source the workspace, then run alongside Dragger's localization stack
in the test patrol simulation:

    ros2 launch articubot_one keepout_mask_publisher.launch.py use_sim_time:=true

The default polygon is robots/dragger/config/keepout_test_patrol_world.yaml.
The mask publisher loads Dragger's nav2_params.yaml by default. Override it
with params_file:=/absolute/path/to/params.yaml.
Pass polygon_file:=/absolute/path/to/polygon.yaml to use another site and
map_frame:=<frame> if the map uses a frame other than map. Set use_sim_time
to match the localization stack. The adapter needs the map topic. GPS mode
also needs /fromLL and the frame reported on odometry/gps.

The launch activates Nav2's Vector Object Server and Costmap Filter Info
Server. Once the adapter submits the polygon, expect a full OccupancyGrid
on /keepout_filter_mask with lethal cells outside the polygon. The info
server advertises the mask on /keepout_costmap_filter_info for Nav2 costmaps
configured with KeepoutFilter.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from articubot_one.launch_utils.helpers import include_launch


def generate_launch_description():
    default_polygon = PathJoinSubstitution([
        FindPackageShare('articubot_one'), 'robots', 'dragger', 'config',
        'keepout_test_patrol_world.yaml',
    ])
    default_params = PathJoinSubstitution([
        FindPackageShare('articubot_one'), 'robots', 'dragger', 'config',
        'nav2_params.yaml',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('polygon_file', default_value=default_polygon),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        include_launch(
            'keepout_mask_publisher',
            ['launch', 'keepout_mask_publisher.launch.py'],
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'polygon_file': LaunchConfiguration('polygon_file'),
                'params_file': LaunchConfiguration('params_file'),
                'map_frame': LaunchConfiguration('map_frame'),
            },
        ),
    ])
