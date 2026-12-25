import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetLaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare
from articubot_one.launch_utils.helpers import (
    include_launch,
    delayed_include,
    namespace_wrap,
)

#
# Generate a launch description for Dragger robot — multi-robot safe version
#
# If launched with "use_sim_time=true", the robot will run in Gazebo simulation.
#
# Multi-robot usage example. On the robots' Raspberry Pis:
#
#   ros2 launch articubot_one dragger.launch.py namespace:=robot1
#   ros2 launch articubot_one dragger.launch.py namespace:=robot2
#
# Every robot runs a fully isolated stack under its namespace.
#

def _resolve_wifi_map(context):
    """Use an explicit Wi-Fi raster, a navigation raster, or the outdoor default."""
    if LaunchConfiguration('wifi_map_source').perform(context) == 'live':
        return []
    if LaunchConfiguration('wifi_version').perform(context) != 'v2':
        return []
    if IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context):
        return []
    explicit = LaunchConfiguration('wifi_map_yaml_path').perform(context)
    navigation_map = LaunchConfiguration('map').perform(context)
    localizer = LaunchConfiguration('localizer_type').perform(context)
    if explicit:
        selected = explicit
    elif navigation_map and localizer in ('map_server', 'amcl'):
        selected = navigation_map
    else:
        # SLAM Toolbox's map argument may be a serialized posegraph, not a raster.
        selected = os.path.join(get_package_share_directory('outdoors_loc_nav'),
                                'assets', 'maps', 'empty_map.yaml')
    return [SetLaunchConfiguration('wifi_map_yaml_path',
                                   os.path.abspath(os.path.expanduser(selected)))]


def generate_launch_description():

    package_name = 'articubot_one'
    robot_model = 'dragger'  # static per robot type

    # Launch arguments (can be overridden)
    namespace = LaunchConfiguration('namespace', default='')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    cartographer_config_dir = LaunchConfiguration('cartographer_config_dir')
    configuration_basename = LaunchConfiguration('configuration_basename')
    hardware_config = LaunchConfiguration('hardware_config', default='')

    robot_world = LaunchConfiguration('robot_world')

    # -------------------------------------------------------
    # Localizers include - use dragger specific localizers launch
    # -------------------------------------------------------

    # Note: 
    #  - we can use 'map_server' here as Dragger is outdoors only and has Navsat to provide map->odom TF
    #  - SLAM Toolbox can save maps in PGM/YAML or serialized format for later use with map_server or itself
    #      these maps are saved in the launch directory (normally ~/robot_ws or ~/launch)
    #  - Map Server can be used to save PGM/YAML maps, here is the command:
    #      ros2 run nav2_map_server map_saver_cli -f <map_name> --ros-args --params-file <path_to_map_server_params.yaml>
    #

    localizer_type = LaunchConfiguration('localizer_type', default='slam_toolbox')

    map_file = LaunchConfiguration('map', default='')

    # You generally want either:
    #   - map_server (with GPS) with empty map, to allow Nav2 to use Local Costmap for obstacle avoidance
    #   - or slam_toolbox (with LIDAR) if you have a previously saved map or have many static features in the environment
    #
    # Dragger uses the global GPS EKF for map->odom in map_server mode.
    # Cartographer owns map->odom when selected.
    #
    # Note: SLAM Toolbox seems to be very ineffective outdoors in my experiments (not many static features).
    #       The Navsat transform keeps drifting even with a good non-RTK GPS signal.
    #       The LIDAR range is limited in sunshine, and there are few features to lock on to.
    #       Therefore, for outdoor use I am using only GPS-based localization with a map_server.
    #       Adding a previously saved map to the map server is possible.
    #
    # See https://github.com/slgrobotics/outdoors_loc_nav
    #     https://github.com/slgrobotics/articubot_one/wiki/Conversations-with-Overlords#question-6
    #
    # Use SLAM Toolbox to map the area, save its /map, then use that saved map with AMCL:
    #     ros2 run nav2_map_server map_saver_cli -f ~/launch/backyard
    # Provide the saved map to AMCL or map_server with the 'map' launch argument:
    #     ros2 launch articubot_one dragger.launch.py localizer_type:=amcl map:=~/launch/backyard.yaml
    #
    # For SLAM Toolbox, we can use a previously saved serialized map:
    #    map:='dragger_map_serial' # previously saved serialized map, relative to launch directory (normally ~/robot_ws)
    #    map:='~/robot_ws/dragger_map_serial' # previously saved serialized map, full path OK too

    localizers_include = include_launch(
        package_name,
        ['robots', robot_model, 'launch', f'{robot_model}.localizers.launch.py'],
        {
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'use_rtk_heading': LaunchConfiguration('use_rtk_heading'),
            'imu_reports_true_north': use_sim_time,  # Gazebo IMU reports true North, real IMU - magnetic.
            'orientation_config_filepath': LaunchConfiguration('orientation_config_filepath'),
             'use_map_orientation_estimator': LaunchConfiguration('use_map_orientation_estimator'),
            'robot_model': robot_model,
            'localizer_type': localizer_type,
            'cartographer_config_dir': cartographer_config_dir,
            'configuration_basename': configuration_basename,
            'map': map_file
        }
    )

    # -------------------------------------------------------
    # Robot State Publisher
    # -------------------------------------------------------
    robot_state_publisher = include_launch(
        package_name,
        ['launch', 'rsp.launch.py'],
        {
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'robot_model': robot_model,
            'hardware_config': hardware_config
        },
    )

    # -------------------------------------------------------
    # Drive & Sensors
    # -------------------------------------------------------
    drive_include = include_launch(
        package_name,
        ['robots', robot_model, 'launch', f'{robot_model}.drive.launch.py'],
        {
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'robot_world': robot_world,
            'robot_model': robot_model
        },
    )

    sensors_include = include_launch(
        package_name,
        ['robots', robot_model, 'launch', f'{robot_model}.sensors.launch.py'],
        {
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'robot_model': robot_model
        },
        condition=UnlessCondition(use_sim_time),  # real robot only
    )

    # -------------------------------------------------------
    # Sonars (real robot + simulation variants)
    # Dragger has four sonars in the corners, we have two separate launch files for them:
    # -------------------------------------------------------

    # Sonar broadcasters for *** real robot ***
    sonars_include = include_launch(
        package_name,
        ['robots', robot_model, 'launch', f'{robot_model}.sonars.launch.py'],
        condition=UnlessCondition(use_sim_time),  # real robot only
    )

    # Sonar topic relays (scan->range) for *** Gazebo simulation ***
    sonars_sim_include = include_launch(
        package_name,
        ['launch', 'sonars_sim.launch.py'],
        condition=IfCondition(use_sim_time),  # simulation only
    )

    wifi_survey_config = PathJoinSubstitution([
        FindPackageShare(package_name),
        'robots',
        robot_model,
        'config',
        'wifi_survey_config.yaml'
    ])

    # -------------------------------------------------------
    # Choose appropriate V1 or V2 branch from
    #   https://github.com/slgrobotics/wifi_logger_visualizer
    #
    # Make sure the correct branch of the Wi-Fi survey is cloned
    #   and built in ~/robot_ws/src/wifi_logger_visualizer
    # -------------------------------------------------------

    wifi_survey_include = include_launch(
        package_name,
        ['launch', 'wifi_survey.launch.py'],
        {
            'config_filepath': wifi_survey_config
        },
        condition=IfCondition(PythonExpression([
            "'", use_sim_time, "'.lower() in ('false', '0') and '",
            LaunchConfiguration('wifi_version'), "' == 'v1'"
        ])),
    )

    wifi_survey_v2_config = PathJoinSubstitution([
        FindPackageShare(package_name), 'robots', robot_model,
        'config', 'wifi_survey_v2_config.yaml'
    ])

    wifi_survey_v2_include = include_launch(
        package_name,
        ['launch', 'wifi_survey_v2.launch.py'],
        {
            'config_filepath': wifi_survey_v2_config,
            'map_yaml_path': LaunchConfiguration('wifi_map_yaml_path'),
            'use_sim_time': use_sim_time,
            'wifi_source': LaunchConfiguration('wifi_source'),
            'map_source': LaunchConfiguration('wifi_map_source'),
            'map_topic': LaunchConfiguration('wifi_map_topic'),
            'temporary_run': LaunchConfiguration('wifi_temporary_run'),
            'wifi_sim_seed': LaunchConfiguration('wifi_sim_seed'),
            'survey': LaunchConfiguration('wifi_active_survey'),
        },
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('wifi_version'), "' == 'v2'"
        ])),
    )

    # -------------------------------------------------------
    # Navigation include - use generic navigation.launch.py
    # -------------------------------------------------------

    docking_config_dir = PathJoinSubstitution([
        FindPackageShare(package_name), 'robots', robot_model, 'config'
    ])
    navigation_include = include_launch(
        package_name,
        ['launch', 'navigation.launch.py'],
        {
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'robot_model': robot_model,
            'enable_docking': LaunchConfiguration('enable_docking'),
            'docking_catalogue': LaunchConfiguration('docking_catalogue'),
            'docking_params_file': LaunchConfiguration('docking_params_file'),
        }
    )

    # see https://github.com/wimblerobotics/robot_operator_webpage
    operator_include = include_launch(
        "robot_operator",
        ["launch", "operator_launch.py"],
        {
            "config": PathJoinSubstitution([
                FindPackageShare(package_name), "robots", robot_model,
                "config", "operator_webpage.yaml"
            ]),
            "use_sim_time": use_sim_time,
        },
    )

    # -------------------------------------------------------
    # Timed includes — Localizers first, Nav2 after
    #
    # Note: TimerAction does not work inside included launch files:
    #       https://chatgpt.com/s/t_691df1a57c6c819194bea42f267a8570
    # -------------------------------------------------------

    # Localizers are run with a delay to allow the IMU and odometry to stabilize
    # Navigation stack is run with a further delay to allow the map to stabilize
    loc_delay = 20.0     # seconds
    nav_delay = 30.0
    op_delay = 40.0      # seconds - after navigation is running, we can start operator webpage
    survey_delay = 45.0  # seconds - after navigation is running, we can start wifi survey

    delayed_loc = delayed_include(loc_delay, "LOCALIZERS", localizers_include)
    delayed_nav = delayed_include(nav_delay, "NAVIGATION", navigation_include)
    delayed_operator = delayed_include(op_delay, "OPERATOR_WEBPAGE", operator_include)
    delayed_wifi_survey = delayed_include(survey_delay, "WIFI_SURVEY", wifi_survey_include)
    delayed_wifi_survey_v2 = delayed_include(survey_delay, "WIFI_SURVEY_V2", wifi_survey_v2_include)

    # -------------------------------------------------------
    # GROUP EVERYTHING UNDER A NAMESPACE FOR MULTI-ROBOT
    #
    # Ensures:
    #   /robot1/tf
    #   /robot1/odom
    #   /robot1/map
    #   /robot1/scan
    #   /robot1/nav2/...
    # -------------------------------------------------------

    namespaced_actions = namespace_wrap(namespace, [
        robot_state_publisher,
        drive_include,
        sensors_include,
        sonars_include,
        sonars_sim_include,
        delayed_loc,
        delayed_nav,
        delayed_operator,
        # Make sure the correct branch of the Wi-Fi survey is cloned and built in ~/robot_ws/src/wifi_logger_visualizer
        # only one of these two will be included, based on wifi_version launch argument:
        #delayed_wifi_survey,
        #delayed_wifi_survey_v2,
    ])

    # -------------------------------------------------------
    # Final LaunchDescription
    # -------------------------------------------------------
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_world', default_value='test_robot_world',
            description='Gazebo world name from assets/worlds, without the .sdf extension',
        ),

        DeclareLaunchArgument('wifi_source', default_value=PythonExpression([
            "'simulated' if '", use_sim_time, "'.lower() in ('true','1') else 'hardware'"
        ]), description='hardware, simulated or topic Wi-Fi input'),
        DeclareLaunchArgument('wifi_map_source', default_value=PythonExpression([
            "'live' if '", use_sim_time, "'.lower() in ('true','1') else 'saved'"
        ]), description='saved raster or live occupancy grid'),
        DeclareLaunchArgument('wifi_map_topic', default_value='map'),
        DeclareLaunchArgument('wifi_temporary_run', default_value='auto'),
        DeclareLaunchArgument('wifi_sim_seed', default_value='42'),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'
        ),

        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Top-level namespace for multi-robot deployment'
        ),

        DeclareLaunchArgument(
            'use_rtk_heading', default_value='true', choices=['true', 'false'],
            description='Use fixed dual-F9P heading in the hardware global EKF'
        ),

        DeclareLaunchArgument(
            'enable_docking', default_value='false', choices=['true', 'false'],
            description='Enable named LiDAR docking; default files are for Test Patrol World simulation'
        ),
        DeclareLaunchArgument('docking_catalogue', default_value=PathJoinSubstitution([
            docking_config_dir, 'docking_test_world_sim.yaml'
        ])),
        DeclareLaunchArgument('docking_params_file', default_value=PathJoinSubstitution([
            docking_config_dir, 'docking_nav2_sim.yaml'
        ])),

        DeclareLaunchArgument('use_map_orientation_estimator', default_value='true'),
        DeclareLaunchArgument('orientation_config_filepath', default_value=''),

        DeclareLaunchArgument(
            'hardware_config', default_value='',
            description='Optional hardware YAML path; empty uses Dragger packaged defaults'
        ),

        DeclareLaunchArgument(
            'wifi_version', default_value='v2', choices=['off', 'v1', 'v2'],
            description='Wi-Fi implementation; requires the matching wifi_logger_visualizer version'
        ),
        DeclareLaunchArgument(
            'wifi_map_yaml_path', default_value='',
            description='V2 raster YAML + PGM; defaults to navigation raster in map_server/AMCL mode, otherwise the outdoor empty map'
        ),
        DeclareLaunchArgument(
            "wifi_active_survey", default_value=PythonExpression([
                "'false' if '", use_sim_time, "'.lower() in ('true','1') else 'true'"
            ]),
            description='V2: run stationary ping/iperf3 tests against the configured target host'
        ),

        DeclareLaunchArgument(
            'localizer_type', default_value='map_server',
            choices=['map_server', 'amcl', 'cartographer', 'slam_toolbox'],
            description='Outdoor localizer to launch'
        ),

        DeclareLaunchArgument(
            'map', default_value='',
            description='Path to map YAML file'
        ),

        DeclareLaunchArgument(
            'cartographer_config_dir',
            default_value=PathJoinSubstitution([FindPackageShare('outdoors_loc_nav'), 'params']),
            description='Directory containing the Cartographer Lua configuration'
        ),

        DeclareLaunchArgument(
            'configuration_basename', default_value='cartographer_lds_2d.lua',
            description='Cartographer Lua configuration filename'
        ),

        LogInfo(msg=[
            '============ starting DRAGGER  namespace="', namespace,
            '"  use_sim_time=', use_sim_time,
            '  robot_model=', robot_model,
            '  localizer_type=', localizer_type
        ]),

        OpaqueFunction(function=_resolve_wifi_map),

        # EVERYTHING runs inside namespace_wrap()
        namespaced_actions,
    ])
