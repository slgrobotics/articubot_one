from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from articubot_one.launch_utils.helpers import include_launch

#
# Generate a launch description for Dragger robot sensors
#
# Sensors are almost always robot-specific, so we have this separate launch file.
#   

def generate_launch_description():

    package_name = 'articubot_one'

    robot_model = 'dragger'  # static per robot type

    # Allow the including launch file to set a namespace via a launch-argument
    namespace = LaunchConfiguration('namespace', default='')

    # Keep the interface compatible with being included from dragger.launch.py
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # sensor nodes don't depend on robot_model and don't use package_name

    # Use an absolute namespace because robot bringup also pushes this namespace.
    # Lidar node - https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/LD14.md
    # DTOF LiDAR STL-19P, 360 Degree Scanning, Anti-Glare 60000Lux, 5000Hz ranging Frequency, 12m Radius ranging
    ldlidar_node = Node(
        package='ldlidar_sl_ros2',
        namespace=PathJoinSubstitution(['/', namespace]),
        executable='ldlidar_sl_ros2_node',
        name='ldlidar_publisher_ld19p',
        output='screen',
        respawn=True,
        respawn_delay=10,
        parameters=[
          {'use_sim_time': use_sim_time},
          {'product_name': 'LDLiDAR_LD14P'},  # LDLiDAR_LD14P setting works for LD-19P LIDAR
          {'laser_scan_topic_name': 'scan'},
          {'range_min': 0.1},
          {'range_max': 12.0},
          {'beam_count_tolerance': 5},
          {'point_cloud_2d_topic_name': 'pointcloud2d'},
          {'frame_id': 'laser_frame'},
          {'port_name': '/dev/ttyUSBLDR'},
          {'serial_baudrate' : 230400}, # LD-19P has 230400 baud rate
          {'limit_scan_rate': 0.0},     # 0 = no limit, to allow the LIDAR to run at its maximum speed of ~10 Hz.
          {'laser_scan_dir': True},
          {'enable_angle_crop_func': False},
          {'angle_crop_min': 135.0},
          {'angle_crop_max': 225.0},
          {'min_intensity': 10},
          {'do_filtering': False},
          {'do_triplets': False}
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
        remappings=[("imu", "imu/data")]
    )

    # IMU node - https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/MPU9250.md
    mpu9250_driver_node = Node(
        package="mpu9250",
        namespace=namespace,
        executable="mpu9250",
        name="mpu9250",
        output='screen',
        respawn=True,
        respawn_delay=4,
        emulate_tty=True,
        parameters=[
          {
            "verbose": True,      # default False
            #"raw_only": True,    # default False ("fusing" mode). When True - only publish raw IMU data - /imu/data_raw and /imu/mag
            "frequency" : 60,
            "i2c_address" : 0x68,
            "i2c_port" : 1,
            "frame_id" : "imu_link",
            "acceleration_scale": [1.0072387165748442, 1.0081436035838134, 0.9932769089604535],
            "acceleration_bias": [0.17038044467587418, 0.20464685207217453, -0.12461014438322202],
            "gyro_bias": [0.0069376404996494, -0.0619247665634732, 0.05717760948453845],
            # use tests/calibrate_mag.py to get mag calibration values
            #"magnetometer_scale": [1.0, 1.0, 1.0],  # should be 1.0 or omitted if "magnetometer_transform" is present
            "magnetometer_bias": [1.879474231677064e-05, 1.2669697764271128e-05, -3.0470527626723397e-05],
            "magnetometer_transform": [
                1.0000000521217702, 1.2535309229370016e-08, -1.6163252600070903e-09,
                1.2535309234403542e-08, 0.9999999234564466, 2.4705503080522403e-08,
                -1.6163252598524059e-09, 2.470550306997046e-08, 1.000000024421789],
            "madgwick_beta": 0.1,       # beta is often in the 0.01–0.2 ballpark, weight of correction from accelerometer/magnetometer vs gyroscope
            "madgwick_use_mag": True
          }
        ],
        remappings=[("imu", "imu/data")]
    )

    # NMEA GPS node - https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/GPS.md
    nmea_gps_node = Node(
        package='nmea_navsat_driver',
        executable='nmea_serial_driver',
        output='screen',
        respawn=True,
        respawn_delay=10,
        parameters=[
            {'port' : '/dev/ttyUSBGPS' },
            {'baud' : 115200 },
            #{'baud' : 38400 },
            {'frame_id' : 'gps_link' },
            {'time_ref_source' : 'gps' },
            {'use_GNSS_time' : False },
            {'useRMC' : False },
            # Standard (non-RTK) fixes use a 4 m EPE fallback.
            # Covariance is (HDOP * EPE)^2. Receiver GST error estimates,
            # when present, override this fallback.
            {'epe_quality1': 4.0},
            # DGPS/SBAS fixes can still drift by several meters.
            {'epe_quality2': 2.0},
        ],
        remappings=[("fix", "gps/fix")]
    )

    # RTK GPS nodes -
    # Dragger's F9Ps share the PX4 lawnmower profile. UART2 on the moving
    # base receives radio corrections and sends its own RTCM to the rover.
    gps_namespace = PathJoinSubstitution(['/', namespace, 'gps'])
    main_namespace = PathJoinSubstitution([gps_namespace, 'main'])
    secondary_namespace = PathJoinSubstitution([gps_namespace, 'secondary'])
    f9p_common = {
        'use_sim_time': use_sim_time,
        'DEVICE_FAMILY': 'F9P',
        'CFG_TMODE_MODE': 0,  # Neither antenna is a fixed reference station.
        'CFG_NAVSPG_DYNMODEL': 4,  # Automotive
        'CFG_NAVSPG_FIXMODE': 3,  # Automatic 2D/3D
        'CFG_NAVSPG_UTCSTANDARD': 3,  # USNO
        'CFG_NAVHPG_DGNSSMODE': 3,  # Allow RTK fixed solutions
        'CFG_ODO_USE_ODO': False,
        'CFG_ODO_USE_COG': False,
        'CFG_ODO_OUTLPVEL': False,
        'CFG_ODO_OUTLPCOG': False,
        'CFG_SEC_JAMDET_SENSITIVITY_HI': True,
        'CFG_RATE_MEAS': 200,  # 5 Hz on both receivers
        'CFG_RATE_NAV': 1,
        'CFG_RATE_TIMEREF': 0,
        # PX4 GNSS mask 19, with QZSS paired with GPS.
        'CFG_SIGNAL_GPS_ENA': True,
        'CFG_SIGNAL_GPS_L2C_ENA': True,
        'CFG_SIGNAL_QZSS_ENA': True,
        'CFG_SIGNAL_QZSS_L1CA_ENA': True,
        'CFG_SIGNAL_QZSS_L1S_ENA': True,
        'CFG_SIGNAL_QZSS_L2C_ENA': True,
        'CFG_SIGNAL_SBAS_ENA': True,
        'CFG_SIGNAL_SBAS_L1CA_ENA': True,
        'CFG_SIGNAL_GLO_ENA': True,
        'CFG_SIGNAL_GLO_L1_ENA': True,
        'CFG_SIGNAL_GLO_L2_ENA': True,
        'CFG_SIGNAL_GAL_ENA': False,
        'CFG_SIGNAL_GAL_E5B_ENA': False,
        'CFG_SIGNAL_BDS_ENA': False,
        'CFG_SIGNAL_BDS_B2_ENA': False,
        # Both correction streams reach the receivers over UART2.
        # Disable ROS topic injection while keeping the hardware input active.
        'RTCM_INPUT_ENABLED': False,
        'CFG_UART2_BAUDRATE': 57600,
        'CFG_UART2INPROT_RTCM3X': True,
        'CFG_UART2INPROT_NMEA': False,
        'CFG_UART2INPROT_UBX': False,
        'CFG_UART2OUTPROT_NMEA': False,
        'CFG_UART2OUTPROT_UBX': False,
        'CFG_USBINPROT_UBX': True,
        'CFG_USBINPROT_RTCM3X': True,
        'CFG_USBINPROT_NMEA': False,
        'CFG_USBOUTPROT_NMEA': False,
        'CFG_USBOUTPROT_UBX': True,
        'CFG_MSGOUT_UBX_NAV_PVT_USB': 1,
        'CFG_MSGOUT_UBX_RXM_RTCM_USB': 1,
        'CFG_MSGOUT_UBX_MON_COMMS_USB': 5,  # Diagnostics at 1 Hz
        'CFG_MSGOUT_UBX_NAV_SIG_USB': 5,
    }

    # you must program Device Serial Strings into the F9Ps for this to work.
    # see https://github.com/aussierobots/ublox_dgnss/blob/main/README.md#multi-device-scenarios
    moving_base = Node(
        package='ublox_dgnss_node',
        executable='ublox_dgnss_node',
        name='ublox_dgnss',
        namespace=secondary_namespace,
        output='screen',
        respawn=True,
        respawn_delay=10,
        parameters=[{
            **f9p_common,
            'DEVICE_SERIAL_STRING': 'bc405281dc',
            'FRAME_ID': 'gps_secondary_link',
            'CFG_UART2OUTPROT_RTCM3X': True,
            # MSM4 observations and moving reference position every epoch.
            'CFG_MSGOUT_RTCM_3X_TYPE1074_UART2': 1,
            'CFG_MSGOUT_RTCM_3X_TYPE1084_UART2': 1,
            'CFG_MSGOUT_RTCM_3X_TYPE1094_UART2': 1,
            'CFG_MSGOUT_RTCM_3X_TYPE1124_UART2': 1,
            'CFG_MSGOUT_RTCM_3X_TYPE1230_UART2': 1,
            'CFG_MSGOUT_RTCM_3X_TYPE4072_0_UART2': 1,
        }],
    )

    rover = Node(
        package='ublox_dgnss_node',
        executable='ublox_dgnss_node',
        name='ublox_dgnss',
        namespace=main_namespace,
        output='screen',
        respawn=True,
        respawn_delay=10,
        parameters=[{
            **f9p_common,
            'DEVICE_SERIAL_STRING': 'd84cb288de',
            'FRAME_ID': 'gps_link',
            'CFG_UART2OUTPROT_RTCM3X': False,
            'CFG_MSGOUT_UBX_NAV_RELPOSNED_USB': 1,
            'CFG_MSGOUT_UBX_NAV_HPPOSLLH_USB': 1,
            'CFG_MSGOUT_UBX_NAV_COV_USB': 1,
            'CFG_MSGOUT_UBX_NAV_STATUS_USB': 1,
        }],
    )

    # Keep the existing NavSatFix interface for navsat_transform_node.
    gps_fix = Node(
        package='ublox_nav_sat_fix_hp_node',
        executable='ublox_nav_sat_fix_hp',
        name='ublox_nav_sat_fix_hp',
        namespace=main_namespace,
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('fix', PathJoinSubstitution([gps_namespace, 'fix']))],
    )

    # We need to run an EKF filter here to ensure its output stabilizes before starting SLAM Toolbox or other Localizers.
    # Localizers/mappers only publish the map to odom transform. The robot needs an EKF filter to publish the odom to base_link transform.
    # "ekf_imu_odom" is needed, providing "a valid transform from your configured odom_frame to base_frame"
    # it does IMU + ODOM fusing. Publishes /odometry/local and TF odom->base_link
    # also, produces odom_topic: /odometry/local which can be used by Nav2
    # see https://github.com/SteveMacenski/slam_toolbox?tab=readme-ov-file#api
    # see slam_toolbox_params.yaml

    ekf_imu_odom = include_launch(
        package_name,
        ['launch', 'ekf_imu_odom.launch.py'],
        {
            'use_sim_time': use_sim_time,
            'robot_model': robot_model,
            'namespace': namespace
        }
    )

    # OAK-D camera launch: We only supply the camera model and its position/rotation relative to the robot base frame.
    # The rest of the launch arguments are defaults from launch/oakd.launch.py
    # As the parent is camera_oakd_link_optical, the current positioning zero values are reasonable
    oakd_camera = include_launch(
        package_name,
        ['launch', 'oakd.launch.py'],
        {
            'use_sim_time': use_sim_time,
            'namespace': namespace,
            'name': 'oak',
            'parent_frame': 'camera_oakd_link_optical',
            'camera_model': 'OAK-D-LITE',
            'cam_pos_x': '0.0',
            'cam_pos_y': '0.0',
            'cam_pos_z': '0.0',
            'cam_roll': '0.0',
            'cam_pitch': '0.0',
            'cam_yaw': '0.0'
        }
    )

    camera_params_file = PathJoinSubstitution([
            FindPackageShare(package_name), 'robots', robot_model, 'config', 'camera_arducam.yaml'
        ])

    # Arducam camera on Raspberry Pi 4 with the Raspberry Pi Camera Module v5 (Sony IMX219) https://www.amazon.com/dp/B0DLGMT7XN
    # using GStreamer
    # see https://github.com/slgrobotics/camera_publisher and robots/dragger/config/camera_arducam.yaml
    camera_publisher_gs_node = Node(
        package='cv_basics',
        namespace=namespace,
        executable='img_publisher_gs',
        name='camera_publisher_gs',
        output='screen',
        parameters=[
            camera_params_file,
        ],
    )

    return LaunchDescription([
        ldlidar_node,
        bno08x_driver_node,
        #mpu9250_driver_node,
        #nmea_gps_node,
        moving_base,
        rover,
        gps_fix,
        ekf_imu_odom,
        camera_publisher_gs_node,
        #oakd_camera
    ])
