"""field.launch.py rtk:= switch: vicpos keeps the current commands, gs18 starts the new bridge."""
import importlib.util
import os

import pytest
from launch import LaunchContext
from launch.actions import ExecuteProcess

LAUNCH = os.path.join(os.path.dirname(__file__), '..', 'launch', 'field.launch.py')
spec = importlib.util.spec_from_file_location('field_launch', LAUNCH)
field_launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(field_launch)

DEFAULTS = {'rtk': 'vicpos', 'gs18_link': 'wlan', 'gs18_host': '192.168.251.2', 'gs18_port': '2101',
            'gs18_mount': 'TR', 'rtk_env': '/home/u/.config/tem-rover/rtk-gs18.env', 'radio_port': '',
            'radio_baud': '38400', 'rtcm_host': '', 'rtcm_port': '5000', 'nmea_port': '12345',
            'rtk_bridge': '/home/u/ros2_ws/rtk_gps_bridge.py', 'ntrip_mount': 'RTXNet-RTCM32',
            'ntrip_proxy_port': '2101'}


def commands(**overrides):
    context = LaunchContext()
    for name, value in {**DEFAULTS, **overrides}.items():
        context.launch_configurations[name] = value
    actions = field_launch.rtk_correction(context)
    assert all(isinstance(action, ExecuteProcess) for action in actions)
    return [[part.perform(context) if hasattr(part, 'perform') else ''.join(
        sub.perform(context) for sub in part) for part in action.cmd] for action in actions]


def test_vicpos_is_the_current_system_unchanged():
    assert commands() == [
        ['python3', '-m', 'scout_navigation.ntrip_proxy', '--listen-port', '2101'],
        ['python3', '/home/u/ros2_ws/rtk_gps_bridge.py', '--tcp-port', '12345', '--mount', 'RTXNet-RTCM32',
         '--ntrip-host', '127.0.0.1', '--ntrip-port', '2101']]


def test_gs18_wlan_uses_the_new_bridge_with_ntrip_v1():
    assert commands(rtk='gs18') == [
        ['python3', '-m', 'scout_navigation.rtk_gps_bridge', '--tcp-port', '12345',
         '--env-file', '/home/u/.config/tem-rover/rtk-gs18.env', '--ntrip-v1',
         '--ntrip-host', '192.168.251.2', '--ntrip-port', '2101', '--mount', 'TR']]


def test_gs18_radio_and_tcp_links():
    assert commands(rtk='gs18', gs18_link='radio', radio_port='/dev/serial/by-id/radio')[0][5:] == [
        '--source', 'serial', '--radio-port', '/dev/serial/by-id/radio', '--radio-baud', '38400']
    assert commands(rtk='gs18', gs18_link='tcp', rtcm_host='192.168.1.5')[0][5:] == [
        '--source', 'tcp', '--rtcm-host', '192.168.1.5', '--rtcm-port', '5000']


@pytest.mark.parametrize('overrides', [{'rtk': 'gps'}, {'rtk': 'gs18', 'gs18_link': 'wifi'},
                                       {'rtk': 'gs18', 'gs18_link': 'radio'},
                                       {'rtk': 'gs18', 'gs18_link': 'tcp'}])
def test_mistakes_stop_the_launch_with_a_message(overrides):
    with pytest.raises(RuntimeError):
        commands(**overrides)


def test_rtk_switch_runs_the_same_chain_inside_the_switch_node():
    from launch_ros.actions import Node
    from scout_navigation.rtk_chains import chain_commands
    context = LaunchContext()
    for name, value in {**DEFAULTS, 'rtk_switch': 'true', 'rtk': 'gs18'}.items():
        context.launch_configurations[name] = value
    actions = field_launch.rtk_correction(context)
    assert len(actions) == 1 and isinstance(actions[0], Node)
    # The switch builds its commands with the same function the launch uses without it
    assert chain_commands('gs18', 'wlan', DEFAULTS.__getitem__) == [('rtk_bridge', commands(rtk='gs18')[0])]
    assert [c for _, c in chain_commands('vicpos', 'wlan', DEFAULTS.__getitem__)] == commands()
