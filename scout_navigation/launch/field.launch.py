"""Whole field experiment in one launch: sensor drivers, navigator, CAN bridge, IMU, dashboard and a bag."""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

PACKAGE_SHARE = get_package_share_directory('scout_navigation')
# Recorded for EKF and control design: IMU at every stage, GNSS, odometry, commands, estimate and status
RECORDED_TOPICS = [
    '/imu/gyr_raw', '/imu/mag_raw', '/imu/gyr_cal', '/imu/mag_cal',
    '/imu/heading/gyro', '/imu/heading/mag', '/imu/heading_kalman', '/imu/data',
    '/gps/fix', '/gps/vel', '/odom', '/cmd_vel', '/estimated_pose', '/survey_status',
    '/emergency_stop', '/survey_mode',
]
LAUNCH = os.path.join(PACKAGE_SHARE, 'launch')
CONFIG = os.path.join(PACKAGE_SHARE, 'config')


def include(path, arguments):
    """Includes another launch file with the given arguments."""
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def launch_rtk_bridge(context):
    """Start the GNSS bridge with the selected correction source."""
    source = LaunchConfiguration('rtk_source').perform(context)
    processes = []
    if source == 'vicpos':
        host = '127.0.0.1'
        port = LaunchConfiguration('ntrip_proxy_port')
        mount = LaunchConfiguration('ntrip_mount')
        # Ask VicPos for plain RTCM because the bridge cannot decode chunked replies.
        processes.append(ExecuteProcess(
            cmd=['python3', '-m', 'scout_navigation.ntrip_proxy', '--listen-port', port],
            name='ntrip_proxy', output='screen'))
    else:
        host = LaunchConfiguration('gs18_host').perform(context)
        port = LaunchConfiguration('gs18_port').perform(context)
        mount = LaunchConfiguration('gs18_mount').perform(context)
        if not all((host, port, mount)):
            raise ValueError('rtk_source:=gs18 requires gs18_host, gs18_port and gs18_mount')

    processes.append(ExecuteProcess(
        cmd=['python3', LaunchConfiguration('rtk_bridge'),
             '--tcp-port', LaunchConfiguration('nmea_port'),
             '--mount', mount, '--ntrip-host', host, '--ntrip-port', port],
        name='rtk_bridge', output='screen'))
    return processes


def generate_launch_description():
    """Navigator, CAN bridge and IMU (hardware.launch.py), dashboard, RTK GNSS and LiDAR."""
    return LaunchDescription([
        DeclareLaunchArgument('site', default_value=os.path.join(CONFIG, 'survey.yaml'),
                              description='Site parameters layered over survey.yaml'),
        DeclareLaunchArgument('payload', default_value=os.path.join(CONFIG, 'payload.yaml')),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('imu_source', default_value='controls'),
        DeclareLaunchArgument('imu_plot', default_value='false'),
        DeclareLaunchArgument('i2c_bus', default_value='auto'),
        DeclareLaunchArgument('calibration_dir', default_value=os.path.expanduser('~/imu_calibration')),
        DeclareLaunchArgument('record', default_value='true', description='Record a bag of RECORDED_TOPICS'),
        DeclareLaunchArgument('bag_dir', default_value=os.path.expanduser(
            os.path.join('~/temrover_bags', time.strftime('field_%Y%m%d_%H%M%S')))),
        DeclareLaunchArgument('gnss', default_value='true'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        # The team's LG290P bridge: finds the receiver's port, feeds it NTRIP corrections, serves its NMEA on TCP
        DeclareLaunchArgument('rtk_bridge', default_value=os.path.expanduser('~/ros2_ws/rtk_gps_bridge.py')),
        DeclareLaunchArgument('nmea_port', default_value='12345'),
        DeclareLaunchArgument('rtk_source', default_value='vicpos', choices=['vicpos', 'gs18']),
        # VicPos network RTK, GDA2020: this mountpoint carries all five constellations (RTCM 3.2 MSM7);
        # GDA2020-RTCM3 has GPS and GLONASS only, which left the receiver stuck in RTK float
        DeclareLaunchArgument('ntrip_mount', default_value='RTXNet-RTCM32'),
        DeclareLaunchArgument('ntrip_proxy_port', default_value='2101'),
        DeclareLaunchArgument('gs18_host', default_value='', description='GS18 WLAN IP address'),
        DeclareLaunchArgument('gs18_port', default_value='', description='GS18 NTRIP caster TCP port'),
        DeclareLaunchArgument('gs18_mount', default_value='', description='GS18 NTRIP mountpoint'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),

        OpaqueFunction(function=launch_rtk_bridge, condition=IfCondition(LaunchConfiguration('gnss'))),
        include(os.path.join(LAUNCH, 'hardware.launch.py'),
                {'site': LaunchConfiguration('site'), 'payload': LaunchConfiguration('payload'),
                 'imu': LaunchConfiguration('imu'), 'imu_source': LaunchConfiguration('imu_source'),
                 'imu_plot': LaunchConfiguration('imu_plot'), 'i2c_bus': LaunchConfiguration('i2c_bus'),
                 'calibration_dir': LaunchConfiguration('calibration_dir')}),
        ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', LaunchConfiguration('bag_dir')] + RECORDED_TOPICS,
                       name='bag_record', output='screen', condition=IfCondition(LaunchConfiguration('record'))),
        include(os.path.join(LAUNCH, 'dashboard.launch.py'), {'usb_camera': LaunchConfiguration('camera')}),

        # The bridge needs a moment to find the receiver and open its port before the driver connects
        TimerAction(period=5.0, condition=IfCondition(LaunchConfiguration('gnss')), actions=[
            Node(package='nmea_navsat_driver', executable='nmea_tcpclient_driver', name='gnss', output='screen',
                 parameters=[{'ip': '127.0.0.1', 'port': LaunchConfiguration('nmea_port')}],
                 # Without a fix every empty sentence is a warning, ten a second
                 ros_arguments=['--log-level', 'error'],
                 remappings=[('fix', 'gps/fix'), ('vel', 'gps/vel')])]),

        # Slamtec's own S2 launch, resolved only when the lidar is enabled
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('sllidar_ros2'), 'launch', 'sllidar_s2_launch.py'])),
            condition=IfCondition(LaunchConfiguration('lidar')),
            launch_arguments={'serial_port': LaunchConfiguration('lidar_port'),
                              'frame_id': 'lidar_link'}.items()),
    ])
