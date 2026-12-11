"""
Dragger-specific localizers launcher.
Includes the generic launch/localizers.launch.py with dragger defaults.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml
from articubot_one.launch_utils.helpers import include_launch, namespace_wrap


def generate_launch_description():
    package_name = 'articubot_one'

    namespace = LaunchConfiguration('namespace', default='')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    imu_reports_true_north = LaunchConfiguration('imu_reports_true_north') # Gazebo IMU reports true North, real IMU - magnetic.
    cartographer_config_dir = LaunchConfiguration('cartographer_config_dir')
    configuration_basename = LaunchConfiguration('configuration_basename')
    robot_model = LaunchConfiguration('robot_model', default='dragger')
    map_file = LaunchConfiguration('map', default='') # can be '' for empty map
    localizer_type = LaunchConfiguration('localizer_type', default='map_server')
    rtabmap_enabled = LaunchConfiguration('rtabmap_enabled', default='false')

    navsat_params_file = PathJoinSubstitution([
        FindPackageShare(package_name), 'robots', robot_model, 'config',
        'navsat_transform.yaml'
    ])
    # Gazebo's IMU already reports true ENU yaw, so zero the magnetic declination for Gazebo.
    navsat_transform_params_file = IfElseSubstitution(
        imu_reports_true_north,
        if_value=RewrittenYaml(
            source_file=navsat_params_file,
            param_rewrites={'magnetic_declination_radians': '0.0'},
            convert_types=True,
        ),
        else_value=navsat_params_file,
    )
    ekf_navsat_params_file = PathJoinSubstitution([
        FindPackageShare(package_name), 'robots', robot_model, 'config',
        'ekf_navsat_params.yaml'
    ])

    # ==========================
    #
    # You generally want either:
    #   - map_server (GPS)
    #   - slam_toolbox (LIDAR)
    #
    # Note: SLAM Toolbox seems to be very ineffective outdoors in my experiments.
    #       The Navsat transform keeps drifting even with a good non-RTK GPS signal.
    #       The LIDAR range is limited in sunshine, and there are few features to lock on to.
    #       Therefore, for outdoor use I am using only GPS-based localization with a map server.
    #       Adding a previously saved map to the map server is possible.
    #
    # See https://github.com/slgrobotics/outdoors_loc_nav
    #     https://github.com/slgrobotics/articubot_one/wiki/Conversations-with-Overlords#question-6
    #
    # ==========================


    # -----------------------------------------------------------------------------------
    # Indoors only
    # Include the generic localizers launcher with dragger defaults
    indoor_localizers = include_launch(
        package_name,
        ['launch', 'localizers.launch.py'],
        {
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'robot_model': robot_model,
            'localizer_type': localizer_type,
            'orientation_config_filepath': LaunchConfiguration('orientation_config_filepath'),
         'use_map_orientation_estimator': LaunchConfiguration('use_map_orientation_estimator'),
            'map': map_file,
        }
    )

    # -----------------------------------------------------------------------------------
    # Outdoors only
    #  - localization with GPS + LIDAR (SLAM Toolbox)
    outdoor_localizers = include_launch(
        "outdoors_loc_nav",
        ['launch', 'outdoors_loc.launch.py'],
        {
            'use_sim_time': use_sim_time,
            'namespace': namespace,
            'localizer': localizer_type,
            'robot_model': robot_model,
            'navsat_transform_params_file': navsat_transform_params_file,
            'ekf_navsat_params_file': ekf_navsat_params_file,
            'slam_params_file': PathJoinSubstitution([
                FindPackageShare(package_name), 'robots', robot_model, 'config',
                'slam_toolbox_params.yaml'
            ]),
            'cartographer_config_dir': cartographer_config_dir,
            'configuration_basename': configuration_basename,
            'map': map_file,
        }
    )

    # Launch visual SLAM/localization with RTAB-Map if requested.
    # Dragger uses a separate Raspberry Pi with dual cameras
    #  - see https://github.com/slgrobotics/ros2_inference_stereo
    rtabmap = include_launch(
        package_name,
        ['launch', 'rtabmap.launch.py'],
        {
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'frame_id': 'base_link',
            'map_frame_id': 'map',
            'database_path': '~/.ros/rtabmap.db',
            'delete_db_on_start': 'true',
            'localization': 'false',
            'odom_topic': '/odometry/local',
            'rgb_topic': '/camera_stereo/rgb/image_raw',
            'depth_topic': '/camera_stereo/depth/image_rect_raw',
            'camera_info_topic': '/camera_stereo/camera_info',
            'subscribe_scan': 'false',
            'scan_topic': '/scan',
            'imu_topic': '/imu/data',
        },
        condition=IfCondition(rtabmap_enabled)
    )

    # -----------------------------------------------------------------------------------
    # Choose indoors or outdoors:
    #robot_localizers = namespace_wrap(namespace, [indoor_localizers, rtabmap])
    orientation = include_launch(
        package_name, ['launch', 'map_orientation.launch.py'],
        {'namespace': '', 'use_sim_time': use_sim_time,
         'robot_model': robot_model,
         'orientation_config_filepath': LaunchConfiguration('orientation_config_filepath'),
         'use_map_orientation_estimator': LaunchConfiguration('use_map_orientation_estimator')},
    )
    robot_localizers = namespace_wrap(namespace, [outdoor_localizers, rtabmap, orientation])

    return LaunchDescription([
        
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'imu_reports_true_north', default_value='false',
            description='True: use zero magnetic declination (i.e. for the Gazebo ENU IMU), set false for a real IMU reporting magnetic North'
        ),
        DeclareLaunchArgument('robot_model', default_value='dragger'),

        DeclareLaunchArgument(
            'localizer_type', default_value='map_server',
            choices=['map_server', 'amcl', 'cartographer', 'slam_toolbox'],
            description='Outdoor localizer to launch'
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

        DeclareLaunchArgument('map', default_value=map_file),
        DeclareLaunchArgument('rtabmap_enabled', default_value='false'),
        DeclareLaunchArgument('use_map_orientation_estimator', default_value='true'),
        DeclareLaunchArgument('orientation_config_filepath', default_value=''),

        LogInfo(msg=[
            '============ starting Dragger LOCALIZERS  namespace="', namespace,
            '"  use_sim_time=', use_sim_time,
            '  robot_model=', robot_model,
            '  localizer_type=', localizer_type,
            '  map=', map_file,
            '  rtabmap_enabled=', rtabmap_enabled
        ]),

        robot_localizers
    ])

