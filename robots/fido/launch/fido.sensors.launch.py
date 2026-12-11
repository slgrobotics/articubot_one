from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from articubot_one.launch_utils.helpers import include_launch

#
# Generate a launch description for Fido robot sensors
#
# Sensors are almost always robot-specific, so we have this separate launch file.
#   

def generate_launch_description():

    package_name = 'articubot_one'

    robot_model = 'fido'  # static per robot type

    # Allow the including launch file to set a namespace via a launch-argument
    namespace = LaunchConfiguration('namespace', default='')

    # Keep the interface compatible with being included from fido.launch.py
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # sensor nodes don't depend on robot_model and don't use package_name

    # Use an absolute namespace because robot bringup also pushes this namespace.
    # Lidar node - https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/LD14.md
    ldlidar_node = Node(
        package='ldlidar_sl_ros2',
        namespace=PathJoinSubstitution(['/', namespace]),
        executable='ldlidar_sl_ros2_node',
        name='ldlidar_publisher_ld14',
        output='screen',
        respawn=True,
        respawn_delay=10,
        parameters=[
          {'use_sim_time': use_sim_time},
          {'product_name': 'LDLiDAR_LD14'},
          {'laser_scan_topic_name': 'scan'},
          {'range_min': 0.1},
          {'range_max': 12.0},
          {'beam_count_tolerance': 5},
          {'point_cloud_2d_topic_name': 'pointcloud2d'},
          {'frame_id': 'laser_frame'},
          {'port_name': '/dev/ttyUSBLDR'},
          {'serial_baudrate' : 115200},
          {'limit_scan_rate': 0.0},     # 0 = no limit, to allow the LIDAR to run at its maximum speed of ~10 Hz.
          {'laser_scan_dir': True},
          # Fido has a vertical bar behind the LiDAR, so we crop angles around 180 degrees:
          {'enable_angle_crop_func': True},
          {'angle_crop_min': 170.0},
          {'angle_crop_max': 190.0},
          {'min_intensity': 0},
          {'do_filtering': False},
          {'do_triplets': False},
        ]
    )

    # IMU node - https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/BNO085%20IMU.md
    bno08x_config_path = PathJoinSubstitution([
        FindPackageShare(package_name), 'config', 'bno085_i2c.yaml'
    ])

    # BNO085 by default has an active DMP (Digital Motion Processor) and does not require running
    #        an imu_filter_madgwick node from imu_tools to fuse raw IMU data into an AHRS orientation quaternion.
    #        The driver takes advantage of that. The device does not need calibration.
    bno08x_driver_node = Node(
        package="bno08x_driver",
        namespace=namespace,
        executable="bno08x_driver",
        name="bno08x_driver",
        output='screen',
        respawn=True,
        respawn_delay=4,
        emulate_tty=True,
        parameters=[bno08x_config_path],
        remappings=[("imu", "imu/data"), ("magnetic_field","imu/mag")]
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

    # Face gesture sensor - https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/FaceGesture.md
    face_gesture_sensor = Node(
        package="face_gesture_sensor",
        namespace=namespace,
        executable="fgs_node",
        name="face_gesture_sensor",
        output='screen',
        respawn=True,
        respawn_delay=4,
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Face gesture perception adapter node - prepares data for Behavior Trees
    perception_adapter = Node(
        package="face_gesture_sensor",
        namespace=namespace,
        executable="perception_adapter",
        name="perception_adapter",
        output='screen',
        respawn=True,
        respawn_delay=4,
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        ldlidar_node,
        bno08x_driver_node,
        ekf_imu_odom,
        #face_gesture_sensor,
        #perception_adapter
    ])
