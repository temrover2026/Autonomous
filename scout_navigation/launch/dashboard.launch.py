"""Operator dashboard: rosbridge for telemetry, MJPEG for the camera, and the page itself on port 8000.

planner:=true (preview, ./run.sh preview) also runs the navigator as a planner only: it lays out the site's lines
(site:=, payload:= as for the field run) and takes the dashboard's Test lines, which it saves for the next start
with that site. Its drive commands go to /preview/cmd_vel, which nothing reads, so it can never move the rover.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = get_package_share_directory('scout_navigation')
WEB = os.path.join(SHARE, 'web')
CONFIG = os.path.join(SHARE, 'config')


def generate_launch_description():
    """rosbridge (9090), video server (8080), optional USB camera, and the web page (8000)."""
    return LaunchDescription([
        DeclareLaunchArgument('usb_camera', default_value='false',
                              description='Publish the real forward camera; off in simulation'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('planner', default_value='false',
                              description='Preview: run the navigator as a planner only (survey lines, Test lines)'),
        DeclareLaunchArgument('site', default_value=os.path.join(CONFIG, 'survey.yaml')),
        DeclareLaunchArgument('payload', default_value=os.path.join(CONFIG, 'payload.yaml')),

        Node(package='scout_navigation', executable='survey_navigator', name='survey_navigator', output='screen',
             condition=IfCondition(LaunchConfiguration('planner')),
             parameters=[os.path.join(CONFIG, 'survey.yaml'), os.path.join(CONFIG, 'rover.yaml'),
                         LaunchConfiguration('payload'), LaunchConfiguration('site'),
                         {'site_file': LaunchConfiguration('site')}],
             # Never drives: nothing listens on /preview/cmd_vel
             remappings=[('cmd_vel', '/preview/cmd_vel')]),

        # Lets the web page read and publish ROS topics over a websocket
        Node(package='rosbridge_server', executable='rosbridge_websocket', output='screen',
             parameters=[{'port': 9090, 'use_sim_time': LaunchConfiguration('use_sim_time')}]),

        # Serves camera topics to the page as a video stream
        Node(package='web_video_server', executable='web_video_server', output='screen',
             parameters=[{'port': 8080, 'default_stream_type': 'ros_compressed'}]),

        # The real forward camera; the simulation has its own
        Node(package='usb_cam', executable='usb_cam_node_exe', name='front_camera', output='screen',
             condition=IfCondition(LaunchConfiguration('usb_camera')),
             parameters=[{'video_device': '/dev/video0', 'image_width': 640, 'image_height': 360,
                          'framerate': 15.0, 'pixel_format': 'yuyv'}],
             remappings=[('image_raw', 'front_camera/image')]),

        # Tailscale, Wi-Fi and Ethernet cable state for the dashboard's Tailscale pill
        Node(package='scout_navigation', executable='network_status', name='network_status', output='screen'),

        # Serves web/index.html
        ExecuteProcess(cmd=['python3', '-m', 'http.server', '8000', '--directory', WEB],
                       output='screen'),
    ])
