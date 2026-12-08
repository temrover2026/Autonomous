"""sensor_switch: IMU and LiDAR on and off on request, never while surveying; problems reported, not hidden.

Fake sensor launches (sleep processes), so nothing touches the I2C bus or the LiDAR.
"""
import json
import time

import pytest
import rclpy
from std_msgs.msg import String

from scout_navigation import sensor_switch


@pytest.fixture
def make_switch(monkeypatch, tmp_path):
    initialised_here = not rclpy.ok()
    if initialised_here:
        rclpy.init()
    (tmp_path / 'bias_file_gyro.csv').write_text('0')
    (tmp_path / 'mag_calibration.csv').write_text('0')
    port, setup = tmp_path / 'ttyUSB0', tmp_path / 'local_setup.bash'
    port.write_text('')
    setup.write_text('')
    monkeypatch.setitem(sensor_switch.SETTINGS, 'calibration_dir', str(tmp_path))
    monkeypatch.setitem(sensor_switch.SETTINGS, 'lidar_port', str(port))
    monkeypatch.setitem(sensor_switch.SETTINGS, 'lidar_setup', str(setup))
    real_command = sensor_switch.SensorSwitch.command
    # The real checks run (calibration files, port, setup file); the launch itself is a sleep
    monkeypatch.setattr(sensor_switch.SensorSwitch, 'command',
                        lambda self, name: (real_command(self, name), ['sleep', '60'])[1])
    nodes = []

    def make(**settings):
        for name, value in settings.items():
            monkeypatch.setitem(sensor_switch.SETTINGS, name, value)
        node = sensor_switch.SensorSwitch()
        nodes.append(node)
        return node
    yield make, port
    for node in nodes:
        node.stop_all()
        node.destroy_node()
    if initialised_here:
        rclpy.shutdown()


def test_starts_as_configured_and_switches(make_switch):
    make, _ = make_switch
    switch = make(imu='true', lidar='false')
    assert switch.state['imu']['on'] and not switch.state['lidar']['on']
    imu_process = switch.processes['imu']
    switch.on_select(String(data='imu off'))
    assert not switch.state['imu']['on'] and imu_process.poll() is not None
    switch.on_select(String(data='lidar on'))
    assert switch.state['lidar']['on'] and switch.processes['lidar'].poll() is None
    switch.on_select(String(data='lidar sideways'))       # not understood: nothing changes
    assert switch.state['lidar']['on']


def test_refused_while_surveying(make_switch):
    make, _ = make_switch
    switch = make(imu='true', lidar='false')
    switch.on_survey_status(String(data=json.dumps({'mode': 'autonomous'})))
    switch.on_select(String(data='imu off'))
    assert switch.state['imu']['on'] and 'surveying' in switch.state['imu']['message']


def test_missing_lidar_and_a_crashed_sensor_are_errors(make_switch):
    make, port = make_switch
    port.unlink()
    switch = make(imu='true', lidar='true')
    assert switch.state['lidar']['stage'] == 'error' and 'plugged in' in switch.state['lidar']['message']
    switch.processes['imu'].kill()                          # the IMU launch dies on its own
    time.sleep(0.2)
    switch.watch()
    assert switch.state['imu']['stage'] == 'error' and not switch.state['imu']['on']
