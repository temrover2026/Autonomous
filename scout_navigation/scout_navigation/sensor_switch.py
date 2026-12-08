"""Sensor switch: starts and stops the IMU and the LiDAR from the dashboard's On / Off buttons.

The dashboard publishes "imu on", "imu off", "lidar on" or "lidar off" on sensors/select. Each sensor runs as its
own launch in its own process group:
    imu    ros2 launch scout_navigation imu.launch.py (the imu_processing chain, or imu_driver)
    lidar  ros2 launch sllidar_ros2 sllidar_s2_launch.py, with only that package sourced from lidar_setup
           (it is built in ~/ros2_ws, not in this workspace)
The navigator copes with either off: no IMU -> the chassis yaw rate; no LiDAR -> no obstacle avoidance.
Changes are refused while the rover is surveying (survey_status mode autonomous): pause first.
GPS On / Off belongs to rtk_switch (rtk/select "off").
Status for the dashboard on sensors/status (std_msgs/String, JSON, 1 Hz).
"""
import json
import os
import shlex
import signal
import subprocess
import threading
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from std_msgs.msg import String

SETTINGS = {
    'imu': 'true', 'lidar': 'true',                  # on at start-up
    'imu_source': 'controls', 'imu_plot': 'false', 'i2c_bus': 'auto', 'i2c_addr': '104',
    'calibration_dir': os.path.expanduser('~/imu_calibration'),
    'lidar_port': '/dev/ttyUSB0',
    'lidar_setup': os.path.expanduser('~/ros2_ws/install/sllidar_ros2/share/sllidar_ros2/local_setup.bash'),
}
SENSORS = ('imu', 'lidar')


ANY_TYPE = ParameterDescriptor(dynamic_typing=True)


def text(value):
    """A parameter value as these settings hold it: true / false for booleans, else str()."""
    return ('true' if value else 'false') if isinstance(value, bool) else str(value)


class SensorSwitch(Node):
    def __init__(self):
        super().__init__('sensor_switch')
        # Any type: a launch file or -p turns "true" into a bool and "12345" into an int; kept as text here
        self.settings = {name: text(self.declare_parameter(name, default, ANY_TYPE).value)
                         for name, default in SETTINGS.items()}
        self.state = {name: {'on': False, 'stage': 'off', 'message': ''} for name in SENSORS}
        self.processes = {}
        self.surveying = False
        self.lock = threading.Lock()
        self.publisher = self.create_publisher(String, 'sensors/status', 1)
        self.create_subscription(String, 'sensors/select', self.on_select, 10)
        self.create_subscription(String, 'survey_status', self.on_survey_status, 1)
        self.create_timer(1.0, self.publish)
        self.create_timer(2.0, self.watch)
        for name in SENSORS:
            if self.settings[name] == 'true':
                self.start(name)

    def on_survey_status(self, message):
        try:
            self.surveying = json.loads(message.data).get('mode') == 'autonomous'
        except ValueError:
            pass

    def on_select(self, message):
        words = message.data.strip().lower().split()
        if len(words) != 2 or words[0] not in SENSORS or words[1] not in ('on', 'off'):
            self.get_logger().warn(f'sensors/select: "{message.data}" not understood (e.g. "imu off")')
            return
        name, on = words[0], words[1] == 'on'
        if self.surveying:
            self.set(name, message=f'not switched {words[1]} while surveying: pause first')
            return
        if on:
            self.start(name)
        else:
            self.stop(name)

    def set(self, name, **fields):
        with self.lock:
            self.state[name].update(fields)
        stage, text = self.state[name]['stage'], self.state[name]['message']
        line = f'{name}: {stage}{" - " + text if text else ""}'
        # One call site per severity: rclpy refuses one call site logging at changing severities
        if stage == 'error':
            self.get_logger().error(line)
        else:
            self.get_logger().info(line)

    # ------------------------------------------------------------------ processes
    def command(self, name):
        s = self.settings
        if name == 'imu':
            missing = [f for f in ('bias_file_gyro.csv', 'mag_calibration.csv')
                       if s['imu_source'] == 'controls' and not os.path.isfile(os.path.join(s['calibration_dir'], f))]
            if missing:
                raise RuntimeError(f'missing {", ".join(missing)} in {s["calibration_dir"]}: calibrate the IMU first')
            return ['ros2', 'launch', 'scout_navigation', 'imu.launch.py', f'imu_source:={s["imu_source"]}',
                    f'imu_plot:={s["imu_plot"]}', f'i2c_bus:={s["i2c_bus"]}', f'i2c_addr:={s["i2c_addr"]}',
                    f'calibration_dir:={s["calibration_dir"]}']
        if not os.path.exists(s['lidar_port']):
            raise RuntimeError(f'{s["lidar_port"]} not found: is the LiDAR plugged in?')
        if not os.path.isfile(s['lidar_setup']):
            raise RuntimeError(f'{s["lidar_setup"]} not found: sllidar_ros2 is not built')
        launch = (f'ros2 launch sllidar_ros2 sllidar_s2_launch.py serial_port:={shlex.quote(s["lidar_port"])} '
                  'frame_id:=lidar_link')
        return ['bash', '-c', f'source {shlex.quote(s["lidar_setup"])} && exec {launch}']

    def start(self, name):
        if name in self.processes and self.processes[name].poll() is None:
            self.set(name, on=True, stage='running', message='')
            return
        try:
            command = self.command(name)
        except RuntimeError as error:
            self.set(name, on=False, stage='error', message=str(error))
            return
        self.processes[name] = subprocess.Popen(command, start_new_session=True)
        self.set(name, on=True, stage='running', message='', started=time.time())

    def stop(self, name):
        process = self.processes.pop(name, None)
        if process is not None and process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        self.set(name, on=False, stage='off', message='')

    def stop_all(self):
        for name in list(self.processes):
            self.stop(name)

    def watch(self):
        """A sensor launch that ended on its own (unplugged, I2C error) is an error on the dashboard."""
        for name, process in list(self.processes.items()):
            if process.poll() is not None:
                del self.processes[name]
                self.set(name, on=False, stage='error',
                         message=f'stopped by itself (exit {process.returncode}): check the cable, then On again')

    def publish(self):
        with self.lock:
            status = {name: dict(self.state[name]) for name in SENSORS}
        status['surveying'] = self.surveying
        self.publisher.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args)
    # Ctrl+C and SIGTERM both stop the sensors / the chain; SIGINT is set explicitly because a program started
    # in the background inherits it ignored
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = SensorSwitch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_all()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
