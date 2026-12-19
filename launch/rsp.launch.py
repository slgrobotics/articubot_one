import shlex

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetLaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

#
# Generate a launch description for robot_state_publisher
#
# Will load the robot description from the "robot.urdf.xacro" file located in the robot's "description" directory
#
# Typical use (see seggy.launch.py):
#    robot_state_publisher = IncludeLaunchDescription(
#        PythonLaunchDescriptionSource(
#            PathJoinSubstitution([FindPackageShare(package_name), 'launch', 'rsp.launch.py'])
#        ),
#        launch_arguments={'namespace': namespace, 'use_sim_time': use_sim_time, 'robot_model': robot_model}.items()
#    )
#

def configure_hardware_argument(context):
    # An empty override preserves each robot Xacro's own default (or no argument).
    path = LaunchConfiguration('hardware_config').perform(context)
    argument = ' ' + shlex.quote('hardware_config:=' + path) if path else ''
    return [SetLaunchConfiguration('hardware_config_xacro_arg', argument)]


def generate_launch_description():

    package_name='articubot_one'

    # Accept a namespace from the parent launch or use an empty default
    namespace = LaunchConfiguration('namespace', default='')

    # Check if we're told to use sim time
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # Robot-specific files reside under the "robots" directory - sim, dragger, plucky, seggy, turtle...
    robot_model = LaunchConfiguration('robot_model', default='')

    # Build substitution-based paths so robot_model can be used at launch-time
    # Path to the robot xacro file (resolved at launch time)
    xacro_file = PathJoinSubstitution([
        FindPackageShare(package_name), 'robots', robot_model, 'description', 'robot.urdf.xacro'
    ])

    # Produce full XML/SDF description by invoking xacro on the substitution path
    # Xacro deprecation warnings must remain visible without aborting launch.
    # Command still raises if xacro returns a nonzero exit status.
    robot_description_sdf = Command(['xacro ', xacro_file, ' sim_mode:=', use_sim_time,
                                     LaunchConfiguration('hardware_config_xacro_arg')],
                                    on_stderr='warn')
    
    # Create a robot_state_publisher node
    # See https://github.com/ros/robot_state_publisher
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        namespace=namespace,
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ParameterValue(robot_description_sdf, value_type=str),
                    #'publish_frequency' : 5.0,  # Defaults to 20.0 Hz. Only affects non-static joints.
                    #'frame_prefix': '',
                    #'ignore_timestamp': 'false'
                    }]
    )

    # Optional nodes to interact with joints from RViz2:
    node_joint_state_publisher = Node(
        package='joint_state_publisher',
        namespace=namespace,
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output=['screen']
    )

    # For publishing and controlling the robot pose in the pop-up GUI:
    node_joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        namespace=namespace,
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output=['screen'],
        # no need to supply SDF source here, it will be picked up from the /robot_description topic by default
        #arguments=[robot_description_sdf]
    )

    # Launch!
    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use sim time if true'),

        DeclareLaunchArgument(
            'hardware_config', default_value='',
            description='Optional hardware YAML path; empty uses the robot Xacro default'),
        OpaqueFunction(function=configure_hardware_argument),

        LogInfo(msg=['============ starting ROBOT STATE PUBLISHER  namespace: "', namespace, '"  use_sim_time: ', use_sim_time, ', robot_model: ', robot_model]),
        LogInfo(msg=['xacro_file: ', xacro_file]),

        node_robot_state_publisher,

        # Either of these two will override the /joint_states topic with zeroes.
        # Normally, joint_state_broadcaster publishes it.
        #node_joint_state_publisher,
        #node_joint_state_publisher_gui
    ])
