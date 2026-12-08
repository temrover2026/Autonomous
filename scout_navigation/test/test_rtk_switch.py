"""rtk_switch: swaps the correction chain on request; a Wi-Fi switch it may not make is reported, not hidden.

Fake chains (sleep processes) and a fake caster, so nothing touches the Wi-Fi or the GNSS receiver.
"""
import subprocess
import time

import pytest
import rclpy
from std_msgs.msg import String

from scout_navigation import rtk_switch


def wait_for(condition, seconds=15.0):
    deadline = time.time() + seconds
    while time.time() < deadline:
        if condition():
            return True
        time.sleep(0.1)
    return False


@pytest.fixture
def make_switch(monkeypatch):
    initialised_here = not rclpy.ok()
    if initialised_here:
        rclpy.init()
    monkeypatch.setattr(rtk_switch, 'chain_commands',
                        lambda source, link, value: [(f'{source}_chain', ['sleep', '60'])])
    monkeypatch.setattr(rtk_switch, 'reachable', lambda host, port, timeout=2.0: True)
    monkeypatch.setattr(rtk_switch.RtkSwitch, 'start_chain',
                        lambda self, commands: self.processes.extend(
                            (name, subprocess.Popen(c, start_new_session=True)) for name, c in commands))
    nodes = []

    def make(**settings):
        for name, value in settings.items():
            monkeypatch.setitem(rtk_switch.SETTINGS, name, value)
        node = rtk_switch.RtkSwitch()
        nodes.append(node)
        return node
    yield make
    for node in nodes:
        node.stop_chain()
        node.destroy_node()
    if initialised_here:
        rclpy.shutdown()


def test_switches_between_the_bases(make_switch):
    switch = make_switch(source='vicpos', switch_wifi='false')
    assert wait_for(lambda: switch.stage == 'running' and switch.source == 'vicpos')
    first = switch.processes[0][1]
    switch.on_select(String(data='gs18'))
    assert wait_for(lambda: switch.stage == 'running' and switch.source == 'gs18')
    assert first.poll() is not None                      # the VicPos chain was stopped
    assert [name for name, _ in switch.processes] == ['gs18_chain']
    switch.on_select(String(data='nonsense'))            # ignored
    time.sleep(0.5)
    assert switch.source == 'gs18'


def test_wifi_switch_without_permission_is_an_error(make_switch, monkeypatch):
    monkeypatch.setattr(rtk_switch, 'active_wifi', lambda device: 'UniWireless')
    real_run = subprocess.run

    def fake_run(command, **kwargs):
        if command[:2] == ['sudo', '-n']:
            return subprocess.CompletedProcess(command, 1, '', 'sudo: a password is required\n')
        return real_run(command, **kwargs)
    monkeypatch.setattr(rtk_switch.subprocess, 'run', fake_run)
    switch = make_switch(source='vicpos', switch_wifi='true')
    assert wait_for(lambda: switch.stage == 'running' and switch.source == 'vicpos')   # already on UniWireless
    switch.on_select(String(data='gs18'))
    assert wait_for(lambda: switch.stage == 'error')
    assert 'sudoers' in switch.message and switch.source is None and switch.processes == []
