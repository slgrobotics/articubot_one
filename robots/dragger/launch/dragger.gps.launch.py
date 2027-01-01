"""
Created by OpenAI GPT-6 (Codex) on 2026-12-22. This code was generated
by AI and likely has not been reviewed by a human.

Launch Dragger's GPS receivers for standalone troubleshooting or normal bringup.

With the ROS workspace sourced, start just the GPS components with:

    ros2 launch articubot_one dragger.gps.launch.py

Stop the standalone launch before starting dragger.sensors.launch.py or
dragger.launch.py. Both already include this file.

Enable exactly one gps_nodes assignment near the end of this file and rebuild
articubot_one after switching modes. All three modes publish NavSatFix on /gps/fix
under the optional robot namespace.

Dual F9P mode requires an F9P driver with CFG_I2COUTPROT_NMEA support. Both receivers must
start with factory defaults except for their saved USB serial strings.
Power-cycle both after using a different RAM configuration.

Dual F9P (default) selects two ZED-F9Ps by USB serial and requests 5 Hz updates.
The rear moving base receives radio corrections and sends its own RTCM stream
to the main rover over UART2 at 57600 baud. Check rel_pos_heading_valid on
/gps/main/ubx_nav_rel_pos_ned before using the reported heading.

See https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/PersistentUSB.md for USB serial setup and troubleshooting.

Single NEO-F10N uses UBX on /dev/ttyUSB0 at 38400 baud and publishes
at 5 Hz. Source ~/gps_ws/install/setup.bash and stop any standalone F10N
driver before launching. GPS L5 uses L1 health for evaluation.

NMEA starts a single nmea_navsat_driver on /dev/ttyUSBGPS at 115200 baud.
See scripts/u-blox/README.md for USB serial setup and RTK diagnostics.
"""


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # NMEA GPS node - https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/GPS.md
    nmea_gps_node = Node(
        package='nmea_navsat_driver',
        executable='nmea_serial_driver',
        namespace=PathJoinSubstitution(['/', namespace]),
        output='screen',
        respawn=True,
        respawn_delay=10,
        parameters=[
            {'use_sim_time': use_sim_time},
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

    gps_namespace = PathJoinSubstitution(['/', namespace, 'gps'])

    # A SparkFun GNSS L1/L5 Breakout - NEO-F10N, SMA  - https://www.sparkfun.com/sparkfun-gnss-l1-l5-breakout-neo-f10n-sma.html
    ublox_f10n_node = Node(
        package='ublox_f10n_node',
        executable='run_f10n.py',
        namespace=gps_namespace,  # Relative fix topic resolves to /<namespace>/gps/fix.
        output='screen',
        respawn=True,
        respawn_delay=10,
        parameters=[{
            'use_sim_time': use_sim_time,
            'port': '/dev/ttyGPS_F10N',
            'baud': 38400,
            'rate_hz': 5,
            'frame_id': 'gps_link',
            'horizontal_covariance_multiplier': 1.0,
            'horizontal_covariance_floor': 3.0,  # m² per horizontal principal axis
            'gps_l5_health_override': True,  # False restores native GPS L5 health checks.
        }],
    )

    # A "dual F9P RTK" configuration is preferred for accurate heading and position.
    # Keep the factory 3D-only fix mode and GPS time reference.
    main_namespace = PathJoinSubstitution([gps_namespace, 'main'])
    secondary_namespace = PathJoinSubstitution([gps_namespace, 'secondary'])
    f9p_common = {
        'use_sim_time': use_sim_time,

        # ** Important: **
        # Both F9Ps must start at factory defaults except for their saved USB serial strings.
        # The launch sets only the required overrides and a few explicit protocol and rate
        # settings in RAM.
        # You must program Device Serial Strings into the F9Ps for this to work.
        # See https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/README.md

        'DEVICE_FAMILY': 'F9P',

        # # Set dual band GPS, and GLONASS, plus SBAS and QZSS - uncomment to override the factory defaults.
        # # (matching dragger_moving_base.py --gnss px4 on both F9Ps).
        # 'CFG_SIGNAL_GPS_ENA': True,
        # 'CFG_SIGNAL_GPS_L1CA_ENA': True,
        # 'CFG_SIGNAL_GPS_L2C_ENA': True,
        # 'CFG_SIGNAL_GLO_ENA': True,
        # 'CFG_SIGNAL_GLO_L1_ENA': True,
        # 'CFG_SIGNAL_GLO_L2_ENA': True,
        # 'CFG_SIGNAL_SBAS_ENA': True,
        # 'CFG_SIGNAL_SBAS_L1CA_ENA': True,
        # 'CFG_SIGNAL_QZSS_ENA': True,
        # 'CFG_SIGNAL_QZSS_L1CA_ENA': True,
        # 'CFG_SIGNAL_QZSS_L1S_ENA': True,
        # 'CFG_SIGNAL_QZSS_L2C_ENA': True,
        # 'CFG_SIGNAL_GAL_ENA': False,
        # 'CFG_SIGNAL_GAL_E5B_ENA': False,
        # 'CFG_SIGNAL_BDS_ENA': False,
        # 'CFG_SIGNAL_BDS_B2_ENA': False,

        # Leave both F9Ps on the factory (GPS, GLONASS, Galileo, BeiDou, SBAS and QZSS) profile.
        # (comment out the CFG_SIGNAL_* lines above to avoid overriding the factory defaults).

        # Navigation mode:
        'CFG_NAVSPG_DYNMODEL': 3,   # 4 = Automotive, 3 = Pedestrian, 2 = Stationary, 0 = Portable (factory default)

        # Frequency at 5 Hz:
        'CFG_RATE_MEAS': 200,
        'CFG_RATE_NAV': 1,

        # Receive corrections over UART2. Disable ROS topic injection.
        'RTCM_INPUT_ENABLED': False,
        'CFG_UART2_BAUDRATE': 57600,
        'CFG_UART2INPROT_RTCM3X': True,
        'CFG_UART2INPROT_UBX': False,

        # Disable NMEA output on every port for reliable 5 Hz RTCM 4072.0.
        'CFG_I2COUTPROT_NMEA': False,
        'CFG_UART1OUTPROT_NMEA': False,
        'CFG_UART2OUTPROT_NMEA': False,
        'CFG_USBOUTPROT_NMEA': False,

        # USB navigation and diagnostics. MON-COMMS was observed every 5 s.
        'CFG_MSGOUT_UBX_NAV_PVT_USB': 1,
        'CFG_MSGOUT_UBX_RXM_RTCM_USB': 1,
        'CFG_MSGOUT_UBX_MON_COMMS_USB': 5,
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

    # Enable exactly one line. All three configurations publish gps/fix.
    gps_nodes = [moving_base, rover, gps_fix]  # Dual F9P RTK (UBX over USB)
    # gps_nodes = [nmea_gps_node]              # Serial NMEA
    # gps_nodes = [ublox_f10n_node]            # Single F10N (UBX protocol over USB serial)

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        *gps_nodes,
    ])
