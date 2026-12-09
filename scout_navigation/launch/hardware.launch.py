"""Real rover: navigator, CAN bridge and the IMU, with the towed train and a site layered over survey.yaml.

The IMU is the imu_processing package (merged from the Controls repository): imu_raw_live reads the ICM-20948,
imu_cal_live applies the saved gyro bias and magnetometer calibration, heading_live fuses them into the Kalman
heading. The navigator takes its yaw rate from /imu/gyr_cal and its heading correction from /imu/heading_kalman.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

CONFIG = os.path.join(get_package_share_directory('scout_navigation'), 'config')
SURVEY = os.path.join(CONFIG, 'survey.yaml')
PAYLOAD = os.path.join(CONFIG, 'payload.yaml')
ROVER = os.path.join(CONFIG, 'rover.yaml')
LAUNCH = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    """Navigator, CAN bridge and, unless imu:=false, the IMU nodes."""
    imu = LaunchConfiguration('imu')
    return LaunchDescription([
        DeclareLaunchArgument('site', default_value=SURVEY,
                              description='Site parameters layered over survey.yaml, e.g. south_lawn.yaml'),
        DeclareLaunchArgument('payload', default_value=PAYLOAD,
                              description='Towed-train parameters; pass survey.yaml when driving without the carts'),
        DeclareLaunchArgument('imu', default_value='true',
                              description='Start the IMU; false runs on the chassis yaw rate'),
        DeclareLaunchArgument('imu_source', default_value='controls',
                              description='controls: imu_processing with Kalman heading; driver: gyro-only imu_driver'),
        DeclareLaunchArgument('imu_plot', default_value='false',
                              description='Open the imu_processing heading plot window (needs a display)'),
        # auto: probe for the ICM-20948 (it moves between bus 1 and 2 across reboots); imu_raw_live's own default is 2
        DeclareLaunchArgument('i2c_bus', default_value='auto', description='I2C bus of the ICM-20948, or auto'),
        DeclareLaunchArgument('i2c_addr', default_value='104', description='I2C address of the ICM-20948 (0x68)'),
        DeclareLaunchArgument('calibration_dir', default_value=os.path.expanduser('~/imu_calibration'),
                              description='Folder with bias_file_gyro.csv and mag_calibration.csv'),
        DeclareLaunchArgument('sensor_switch', default_value='false',
                              description='true: sensor_switch starts the IMU (field.launch.py), not this file'),

        Node(package='scout_navigation', executable='survey_navigator', name='survey_navigator',
             output='screen', emulate_tty=True,
             parameters=[SURVEY, ROVER, LaunchConfiguration('payload'), LaunchConfiguration('site'),
                         {'site_file': LaunchConfiguration('site')}],
             # Calibrated gyro and accelerometer from imu_cal_live; imu_driver publishes imu/data itself
             remappings=[('imu/data', PythonExpression(
                 ["'/imu/gyr_cal' if '", LaunchConfiguration('imu_source'), "' == 'controls' else 'imu/data'"]))]),

        Node(package='scout_navigation', executable='scout_can_bridge', name='scout_can_bridge',
             output='screen', parameters=[SURVEY]),

        # The IMU, unless sensor_switch runs it (the dashboard's IMU On / Off)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(LAUNCH, 'imu.launch.py')),
            condition=IfCondition(PythonExpression(
                ["'", imu, "' == 'true' and '", LaunchConfiguration('sensor_switch'), "' != 'true'"])),
            launch_arguments={name: LaunchConfiguration(name) for name in
                              ('imu_source', 'imu_plot', 'i2c_bus', 'i2c_addr', 'calibration_dir')}.items()),
    ])
