"""Whole field experiment in one launch: sensor drivers, navigator, CAN bridge, IMU, dashboard and a bag."""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from scout_navigation.rtk_chains import chain_commands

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


def rtk_correction(context):
    """The RTK correction chain picked with rtk:= (commands in scout_navigation.rtk_chains)

    vicpos (default, the current system): VicPos network RTK (the UniMelb base) over the internet, through the
        team's bridge (~/ros2_ws/rtk_gps_bridge.py, its own VicPos account) and the NTRIP 1.0 proxy.
    gs18 (the new system): the team's Leica GS18 I base, through scout_navigation.rtk_gps_bridge.
        gs18_link:=wlan  (default) the GS18's built-in NTRIP caster over its WLAN (NTRIP v1, mount TR);
                         the rover's Wi-Fi must be on the GS18 network (192.168.251.1, GS18 at .2)
        gs18_link:=radio UHF radio modem on radio_port receiving the GS18's internal radio
        gs18_link:=tcp   raw RTCM over TCP from rtcm_host:rtcm_port
        The caster login comes from rtk_env (RTK_USER / RTK_PASSWORD), never from this repository.
    rtk_switch:=true (default) runs the chain inside the rtk_switch node, so the dashboard can swap between
        the UniMelb and the GS18 base while running (it moves the Wi-Fi too); rtk:= is then the base it starts on.
    Both serve the receiver's NMEA on nmea_port for the gnss driver, so nothing after this changes.
    """
    value = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    system, link = value('rtk'), value('gs18_link')
    chain = chain_commands(system, link, value)           # checks the choice, also when switching
    if context.launch_configurations.get('rtk_switch', 'false') == 'true':
        names = ['gs18_link', 'nmea_port', 'rtk_bridge', 'ntrip_mount', 'ntrip_proxy_port', 'gs18_host',
                 'gs18_port', 'gs18_mount', 'rtk_env', 'radio_port', 'radio_baud', 'rtcm_host', 'rtcm_port']
        return [Node(package='scout_navigation', executable='rtk_switch', name='rtk_switch', output='screen',
                     parameters=[{'source': system, **{name: value(name) for name in names}}])]
    return [ExecuteProcess(cmd=command, name=name, output='screen') for name, command in chain]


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
        DeclareLaunchArgument('sensor_switch', default_value='true',
                              description='IMU and LiDAR run under sensor_switch (dashboard On / Off); '
                                          'imu:= and lidar:= are then how they start'),
        DeclareLaunchArgument('camera', default_value='true'),
        # The team's LG290P bridge: finds the receiver's port, feeds it NTRIP corrections, serves its NMEA on TCP
        DeclareLaunchArgument('rtk_bridge', default_value=os.path.expanduser('~/ros2_ws/rtk_gps_bridge.py')),
        DeclareLaunchArgument('nmea_port', default_value='12345'),
        # VicPos network RTK, GDA2020: this mountpoint carries all five constellations (RTCM 3.2 MSM7);
        # GDA2020-RTCM3 has GPS and GLONASS only, which left the receiver stuck in RTK float
        DeclareLaunchArgument('ntrip_mount', default_value='RTXNet-RTCM32'),
        DeclareLaunchArgument('ntrip_proxy_port', default_value='2101'),
        # Which RTK corrections (see rtk_correction): vicpos = current VicPos system, gs18 = the team's GS18 base
        DeclareLaunchArgument('rtk', default_value='vicpos', description='vicpos (current) or gs18 (GS18 base)'),
        DeclareLaunchArgument('rtk_switch', default_value='true',
                              description='Run the RTK chain in rtk_switch so the dashboard can change the base'),
        DeclareLaunchArgument('gs18_link', default_value='wlan', description='rtk:=gs18 only: wlan, radio or tcp'),
        DeclareLaunchArgument('gs18_host', default_value='192.168.251.2'),
        DeclareLaunchArgument('gs18_port', default_value='2101'),
        DeclareLaunchArgument('gs18_mount', default_value='TR'),
        DeclareLaunchArgument('rtk_env', default_value=os.path.expanduser('~/.config/tem-rover/rtk-gs18.env'),
                              description='RTK_USER / RTK_PASSWORD for the GS18 caster (chmod 600)'),
        DeclareLaunchArgument('radio_port', default_value=''),
        DeclareLaunchArgument('radio_baud', default_value='38400'),
        DeclareLaunchArgument('rtcm_host', default_value=''),
        DeclareLaunchArgument('rtcm_port', default_value='5000'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('path_log', default_value='true',
                              description='Save the real-time and projected path (~/temrover_path_logs)'),
        DeclareLaunchArgument('path_log_dir', default_value=os.path.expanduser('~/temrover_path_logs')),
        DeclareLaunchArgument('loupe', default_value='true',
                              description="Forward the EM Loupe's web dashboard to port loupe_port (loupe_setup.sh)"),
        DeclareLaunchArgument('loupe_port', default_value='8090'),

        include(os.path.join(LAUNCH, 'hardware.launch.py'),
                {'site': LaunchConfiguration('site'), 'payload': LaunchConfiguration('payload'),
                 'imu': LaunchConfiguration('imu'), 'imu_source': LaunchConfiguration('imu_source'),
                 'imu_plot': LaunchConfiguration('imu_plot'), 'i2c_bus': LaunchConfiguration('i2c_bus'),
                 'calibration_dir': LaunchConfiguration('calibration_dir'),
                 'sensor_switch': LaunchConfiguration('sensor_switch')}),
        # IMU and LiDAR On / Off from the dashboard (or started here directly with sensor_switch:=false)
        Node(package='scout_navigation', executable='sensor_switch', name='sensor_switch', output='screen',
             condition=IfCondition(LaunchConfiguration('sensor_switch')),
             parameters=[{name: LaunchConfiguration(name) for name in
                          ('imu', 'lidar', 'imu_source', 'imu_plot', 'i2c_bus', 'calibration_dir', 'lidar_port')}]),
        ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', LaunchConfiguration('bag_dir')] + RECORDED_TOPICS,
                       name='bag_record', output='screen', condition=IfCondition(LaunchConfiguration('record'))),
        include(os.path.join(LAUNCH, 'dashboard.launch.py'), {'usb_camera': LaunchConfiguration('camera')}),
        # Real-time path and the dashboard's 3 s projection, saved as CSV with a summary and plot on exit
        Node(package='scout_navigation', executable='path_logger', name='path_logger', output='screen',
             parameters=[{'log_dir': LaunchConfiguration('path_log_dir'), 'horizon': 3.0}],
             condition=IfCondition(LaunchConfiguration('path_log'))),
        # EM Loupe on the Ethernet: its own dashboard at http://<lattepanda>:loupe_port/ (and its websocket
        # port 50800 under the same number), status for the Loupe pill
        Node(package='scout_navigation', executable='loupe_link', name='loupe_link', output='screen',
             parameters=[{'listen_port': LaunchConfiguration('loupe_port')}],
             condition=IfCondition(LaunchConfiguration('loupe'))),

        # RTK corrections: rtk:=vicpos (current) or rtk:=gs18 (the team's GS18 base)
        OpaqueFunction(function=rtk_correction, condition=IfCondition(LaunchConfiguration('gnss'))),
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
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('lidar'), "' == 'true' and '",
                                                    LaunchConfiguration('sensor_switch'), "' != 'true'"])),
            launch_arguments={'serial_port': LaunchConfiguration('lidar_port'),
                              'frame_id': 'lidar_link'}.items()),
    ])
