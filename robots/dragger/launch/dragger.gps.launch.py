"""
Created by OpenAI GPT-6 (Codex) on 2026-12-22. This code was generated
by AI and likely has not been reviewed by a human.

Launch Dragger's GPS receivers for standalone troubleshooting or normal bringup.

With the ROS workspace sourced, start just the GPS components with:

    ros2 launch articubot_one dragger.gps.launch.py

Stop the standalone launch before starting dragger.sensors.launch.py or
dragger.launch.py. Both already include this file.

Enable exactly one gps_nodes assignment near the end of this file and rebuild
articubot_one after switching modes. Both modes publish NavSatFix on /gps/fix
under the optional robot namespace.

UBX (default) selects two ZED-F9Ps by USB serial and requests 5 Hz updates.
The rear moving base receives radio corrections and sends its own RTCM stream
to the main rover over UART2 at 57600 baud. Check rel_pos_heading_valid on
/gps/main/ubx_nav_rel_pos_ned before using the reported heading.

NMEA starts a single nmea_navsat_driver on /dev/ttyUSBGPS at 115200 baud.
See scripts/u-blox/README.md for USB serial setup and RTK diagnostics.
"""


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogError
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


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

    # RTK GPS nodes -
    # Both F9Ps use the signal selection from the successful 5 Hz TX2 test.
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
        # Dual-band GPS, Galileo, BeiDou and GLONASS, plus SBAS and QZSS.
        'CFG_SIGNAL_GPS_ENA': True,
        'CFG_SIGNAL_GPS_L1CA_ENA': True,
        'CFG_SIGNAL_GPS_L2C_ENA': True,
        'CFG_SIGNAL_QZSS_ENA': True,
        'CFG_SIGNAL_QZSS_L1CA_ENA': True,
        'CFG_SIGNAL_QZSS_L1S_ENA': False,  # F9P factory signal profile
        'CFG_SIGNAL_QZSS_L2C_ENA': True,
        'CFG_SIGNAL_SBAS_ENA': True,
        'CFG_SIGNAL_SBAS_L1CA_ENA': True,
        'CFG_SIGNAL_GLO_ENA': True,
        'CFG_SIGNAL_GLO_L1_ENA': True,
        'CFG_SIGNAL_GLO_L2_ENA': True,
        'CFG_SIGNAL_GAL_ENA': True,
        'CFG_SIGNAL_GAL_E1_ENA': True,
        'CFG_SIGNAL_GAL_E5B_ENA': True,
        'CFG_SIGNAL_BDS_ENA': True,
        'CFG_SIGNAL_BDS_B1_ENA': True,
        'CFG_SIGNAL_BDS_B2_ENA': True,
        # Both correction streams reach the receivers over UART2.
        # Disable ROS topic injection while keeping the hardware input active.
        'RTCM_INPUT_ENABLED': False,
        'CFG_UART2_BAUDRATE': 57600,
        'CFG_UART2INPROT_RTCM3X': True,
        'CFG_UART2INPROT_NMEA': False,
        'CFG_UART2INPROT_UBX': False,
        'CFG_UART1OUTPROT_NMEA': False,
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

    # The installed driver lacks CFG_I2COUTPROT_NMEA. Finish the RAM-only
    # USB serial operation before either libusb node detaches cdc_acm.
    def start_ubx(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [LogError(msg='F9P preparation failed. GPS nodes were not started.')]
        return [moving_base, rover, gps_fix]

    prepare_ubx = ExecuteProcess(
        cmd=['python3', PathJoinSubstitution([
            FindPackageShare('articubot_one'), 'scripts', 'u-blox', 'dragger_f9p_prepare.py'
        ])],
        output='screen',
        on_exit=start_ubx,
    )

    # Enable exactly one line. Both configurations publish gps/fix.
    gps_nodes = [prepare_ubx]  # Dual F9P RTK (UBX)
    # gps_nodes = [nmea_gps_node]              # Serial NMEA

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        *gps_nodes,
    ])
