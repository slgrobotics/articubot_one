from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch.actions import DeclareLaunchArgument, LogInfo, IncludeLaunchDescription, GroupAction, RegisterEventHandler, SetEnvironmentVariable, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessStart
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString
from articubot_one.launch_utils.helpers import include_launch

#
# Generate a launch description for a typical differential drive robot drive system
#
# This includes the necessary controllers for the Gazebo-resident Controller Manager:
# - twist mux for cmd_vel arbitration
# - diff drive,
# - joint state broadcaster,
#
# Also contains Gazebo and RViz launching, simulated robot spawning, and ROS-Gazebo bridging.
#
# Use example (see seggy.drive.launch.py):
# drive_sim_launch_path = PathJoinSubstitution([FindPackageShare(package_name), 'launch', 'drive_sim.launch.py'])
# drive_sim_launch = IncludeLaunchDescription(
#     PythonLaunchDescriptionSource(drive_sim_launch_path),
#     launch_arguments={
#         'namespace': namespace,
#         'use_sim_time': use_sim_time,
#         'robot_model': robot_model,
#         # 'robot_world': 'empty_world', # see assets/worlds/*.sdf Default: 'test_robot_world'
#         # 'initial_x': '1.0',
#         # 'initial_y': '1.0',
#         # 'initial_z': '20.0',
#         # 'initial_yaw': '1.57'
#     }.items(),
#     condition=IfCondition(use_sim_time)
# )

def camera_republishers(namespace, use_sim_time):
    """Add compressed transports alongside the raw topics in gz_ros_bridge.yaml."""
    streams = [
        ('camera/image_raw', 'compressed'),
        ('camera_stereo/rgb/image_raw', 'compressed'),
        ('camera_stereo/depth/image_rect_raw', 'compressedDepth'),
        ('oak/rgb/image_rect', 'compressed'),
        ('oak/stereo/image_raw', 'compressedDepth'),
    ]
    return [
        Node(
            package='image_transport',
            executable='republish',
            name='republish_' + topic.replace('/', '_'),
            namespace=PathJoinSubstitution(['/', namespace]),
            parameters=[{
                'use_sim_time': use_sim_time,
                'in_transport': 'raw',
                'out_transport': transport,
            }],
            remappings=[('in', topic), (f'out/{transport}', f'{topic}/{transport}')],
            output='screen',
        )
        for topic, transport in streams
    ]


def generate_launch_description():

    package_name='articubot_one'

    # Accept a namespace from the parent launch or use an empty default
    namespace = LaunchConfiguration('namespace', default='')

    # Check if we're told to use sim time
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # Robot-specific files reside under the "robots" directory - seggy, dragger, fido, plucky, turtle...
    robot_model = LaunchConfiguration('robot_model', default='')

    # can be one of the files in assets/worlds: 
    robot_world = LaunchConfiguration('robot_world', default='')

    initial_x = LaunchConfiguration('initial_x', default='0.0') # meters, positive - towards East
    initial_y = LaunchConfiguration('initial_y', default='0.0') # meters, positive - towards North
    initial_z = LaunchConfiguration('initial_z', default='0.4') # let the robot gently settle on the ground plane
    initial_yaw = LaunchConfiguration('initial_yaw', default='0.333') # radians, related to 0=East, default - 30 degrees towards North

    # Include twist_mux for command velocity arbitration
    twist_mux = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package_name), 'launch', 'twist_mux.launch.py'])
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    #
    # Start Gazebo (Harmonic, Ionic) (GZ, Ignition)
    # -- set gazebo sim resource path for worlds and meshes (STLs):
    gazebo_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            PathJoinSubstitution([FindPackageShare(package_name), 'assets', 'worlds']),
            TextSubstitution(text=':'),
            PathJoinSubstitution([FindPackageShare(package_name), 'assets'])
        ]
    )

    # Specify the world SDF:
    gazebo_arguments = LaunchDescription([
            DeclareLaunchArgument('world', default_value=robot_world, description='Gz sim Test World'),
        ]
    )

    # -- how to launch Gazebo UI:
    gazebo_ui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments=[
            ('gz_args', [LaunchConfiguration('world'),
                '.sdf',
                ' -v 4',
                ' -r']
            )
        ]
    )

    # spawn entity (robot model) in the Gazebo gz_sim
    # see arguments:  ros2 run ros_gz_sim create --helpshort
    spawn_sim_robot = Node(
        package='ros_gz_sim',
        executable='create',
        namespace=namespace,
        arguments=[
            '-name', robot_model,
            '-topic', '/robot_description',
            # Robot's starting position on the Grid:
            '-x', initial_x, # positive - towards East
            '-y', initial_y, # positive - towards North
            '-z', initial_z, # positive - up. default 0.4 meters - let it gently settle on the ground plane
            '-Y', initial_yaw, # yaw (heading) in radians, related to 0=East, e.g. 0.333 = 30 degrees towards North
            '-allow_renaming', 'true'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen')

    rviz_and_joystick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package_name), 'launch', 'launch_rviz.launch.py'])
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # Bridge ROS topics and Gazebo messages for establishing communication

    gz_model_name = robot_model  # see spawn_sim_robot 'name' above, it becomes "gz model" for all gz queries

    namespaced_gz_bridge_config_path = ReplaceString(
        source_file=PathJoinSubstitution([FindPackageShare(package_name), 'config', 'gz_ros_bridge.yaml']),
        replacements={"<model_name>": gz_model_name, "<namespace>": namespace, "///": "/", "//": "/"},
    )

    # Use an absolute namespace because robot bringup also pushes this namespace.
    gz_bridge = Node(
        package='ros_gz_bridge',
        namespace=PathJoinSubstitution(['/', namespace]),
        executable='parameter_bridge',
        parameters=[{
            'config_file': namespaced_gz_bridge_config_path,
            'qos_overrides./tf_static.publisher.durability': 'transient_local',
        }],
        output='screen'
    )

    #
    # Gazebo-related variations of spawners
    # 
    # No need to run controller_manager - it runs within Gazebo ROS2 Bridge.
    # We only need to point spawners to the correct controller_manager instance in the arguments.
    # Only configure controllers, after the robot shows up live in GZ:

    def launch_controller_spawners(context):
        # Resolve delayed process arguments while the robot launch scope is active.
        # Lyrical no longer forwards controller-manager ROS arguments to controllers.
        # Pass the robot's parameter file explicitly when loading each controller.
        controller_params = PathJoinSubstitution([
            FindPackageShare(package_name), 'robots', robot_model, 'config', 'controllers.yaml'
        ]).perform(context)
        controller_namespace = namespace.perform(context)

        joint_broad_spawner = Node(
            package="controller_manager",
            namespace=controller_namespace,
            executable="spawner",
            arguments=["joint_broad", "--controller-manager", "/controller_manager",
                       "--param-file", controller_params],
            output="screen"
        )

        diff_drive_spawner = Node(
            package="controller_manager",
            namespace=controller_namespace,
            executable="spawner",
            arguments=["diff_cont", "--controller-manager", "/controller_manager",
                       "--param-file", controller_params,
                       "--controller-ros-args", "--remap /tf:=diff_cont/tf" # isolate TFs, if published.
                       # remappings don't work in simulation. Use relay. They aren't needed anyway, all is configured to subscribe to /diff_cont/odom topic.
                       #"--controller-ros-args", "--remap odom:=/odom", # remap odom to root namespace, if needed
                       #"--controller-ros-args", "--remap /tf:=diff_cont/tf" # isolate TFs, if published (it is not, "enable_odom_tf:false" in controllers.yaml).
                       ],
            output="screen"
        )

        delayed_joint_broad_spawner = RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=spawn_sim_robot,
                on_start=[joint_broad_spawner],
            )
        )

        delayed_diff_drive_spawner = RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=joint_broad_spawner,
                on_start=[diff_drive_spawner],
            )
        )

        return [delayed_diff_drive_spawner, delayed_joint_broad_spawner]

    # =========================================================================

    # have Gazebo and drive system launched as separate groups:

    gz_include = GroupAction(
        actions=[

            #SetRemap(src='diff_cont/odom', dst='odom'),

            gazebo_resource_path,
            gazebo_arguments,
            gazebo_ui,
            spawn_sim_robot,
            gz_bridge,
            *camera_republishers(namespace, use_sim_time),
            Node(
                package='articubot_one',
                executable='run_battery_state_compat.py',
                namespace=namespace,
                parameters=[{'simulated': True}],
                output='screen',
            ),
            #odom_relay,
        ]
    )

    drive_include = GroupAction(
        actions=[
            rviz_and_joystick,
            twist_mux,
            OpaqueFunction(function=launch_controller_spawners),
            #waypoint_follower    # or, "ros2 run articubot_one xy_waypoint_follower.py"
        ]
    )

    # We need to run an EKF filter here to ensure its output stabilizes before starting SLAM Toolbox or other Localizers.
    # Localizers/mappers only publish the map to odom transform. The robot needs an EKF filter to publish the odom to base_link transform.
    ekf_imu_odom = include_launch(
        package_name,
        ['launch', 'ekf_imu_odom.launch.py'],
        {
            'use_sim_time': use_sim_time,
            'robot_model': robot_model,
            'namespace': namespace
        }
    )

    # Madgwick filter node to compute orientation quaternion *ONLY from raw IMU data* - do not run with "fusing" IMUs!
    # publishes to "imu/data" topic
    # https://github.com/CCNYRoboticsLab/imu_tools
    # sudo apt install ros-${ROS_DISTRO}-imu-tools
    madgwick_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter',
        output='screen',
        parameters=[{
            "stateless": False,
            "use_mag": True,
            "publish_tf": False,
            "reverse_tf": False,
            "fixed_frame": "imu_link",
            "constant_dt": 0.0,
            "publish_debug_topics": False,
            "world_frame": "enu",
            "gain": 0.03,
            "zeta": 0.0,
            "mag_bias_x": 0.0,
            "mag_bias_y": 0.0,
            "mag_bias_z": 0.0,
            "orientation_stddev": 0.0
        }],
        #remappings=[("imu/mag", "imu/mag"), ("imu/data_raw", "imu/data_raw"), ("imu/data", "imu/data")],
    )


    # Launch them all!

    return LaunchDescription([

        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Namespace for drive nodes'),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'),

        DeclareLaunchArgument(
            'robot_model',
            default_value='',
            description='Robot model (e.g., seggy, plucky, dragger)'),

        DeclareLaunchArgument(
            'robot_world',
            default_value='test_robot_world',
            description='Robot world (e.g., test_robot_world, empty_world, baylands)'),

        LogInfo(msg=['============ starting ROBOT DRIVE (SIM)  namespace: "', namespace, '"  use_sim_time: ', use_sim_time, ', robot_model: ', robot_model, ', robot_world: ', robot_world]),

        gz_include,
        drive_include,
        #madgwick_filter_node,
        ekf_imu_odom
    ])
