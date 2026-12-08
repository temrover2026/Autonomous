"""RTK base switch: runs the correction chain and swaps it between the UniMelb (VicPos) and the GS18 base.

The dashboard publishes "vicpos", "gs18" or "off" (GPS Off: the chain stops, so no GPS data) on rtk/select.
Changes are refused while the rover is surveying (survey_status mode autonomous). A switch
    1. stops the running chain (the gnss driver keeps running and reconnects on its own),
    2. moves the LattePanda's Wi-Fi when the other base needs it: the GS18 sends its corrections over its own
       Wi-Fi network (profile wifi_gs18), VicPos over the internet (profile wifi_internet),
    3. checks the caster answers, then starts the other chain (rtk_chains.chain_commands, as field.launch.py).
Status for the dashboard on rtk/status (std_msgs/String, JSON, 1 Hz).

The Wi-Fi switch runs `sudo -n /usr/bin/nmcli connection up <profile>`: NetworkManager asks for a password over
SSH, so the LattePanda needs, once, a sudoers rule allowing exactly those two commands (Controls FieldGuide):
    tem-rover ALL=(root) NOPASSWD: /usr/bin/nmcli connection up gs18, /usr/bin/nmcli connection up UniWireless
On the GS18 network there is no internet: Tailscale drops, so reach the dashboard over the Ethernet cable.
"""
import json
import os
import queue
import signal
import socket
import subprocess
import threading
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from std_msgs.msg import String

from .rtk_chains import chain_commands

SOURCES = {'vicpos': 'UniMelb (VicPos)', 'gs18': 'GS18'}
SETTINGS = {
    'source': 'vicpos', 'gs18_link': 'wlan', 'nmea_port': '12345',
    'rtk_bridge': os.path.expanduser('~/ros2_ws/rtk_gps_bridge.py'), 'ntrip_mount': 'RTXNet-RTCM32',
    'ntrip_proxy_port': '2101', 'gs18_host': '192.168.251.2', 'gs18_port': '2101', 'gs18_mount': 'TR',
    'rtk_env': os.path.expanduser('~/.config/tem-rover/rtk-gs18.env'), 'radio_port': '', 'radio_baud': '38400',
    'rtcm_host': '', 'rtcm_port': '5000',
    # Wi-Fi: profile per base, the device they share, and whether to move it at all
    'wifi_gs18': 'gs18', 'wifi_internet': 'UniWireless', 'wifi_device': 'wlo1', 'switch_wifi': 'true',
    # What "the caster answers" means for VicPos (the GS18's is gs18_host:gs18_port)
    'vicpos_caster': 'gnss.vicpos.com.au:2020',
}


def active_wifi(device):
    """Name of the connection active on the Wi-Fi device, or '' (none or nmcli missing)."""
    try:
        out = subprocess.run(['nmcli', '-t', '-f', 'NAME,DEVICE', 'connection', 'show', '--active'],
                             capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return ''
    for line in out.splitlines():
        name, _, dev = line.rpartition(':')
        if dev == device:
            return name.replace('\\:', ':')
    return ''


def reachable(host, port, timeout=2.0):
    try:
        with socket.create_connection((host, int(port)), timeout=timeout):
            return True
    except (OSError, ValueError):
        return False


ANY_TYPE = ParameterDescriptor(dynamic_typing=True)


def text(value):
    """A parameter value as these settings hold it: true / false for booleans, else str()."""
    return ('true' if value else 'false') if isinstance(value, bool) else str(value)


class RtkSwitch(Node):
    def __init__(self):
        super().__init__('rtk_switch')
        # Any type: a launch file or -p turns "true" into a bool and "12345" into an int; kept as text here
        self.settings = {name: text(self.declare_parameter(name, default, ANY_TYPE).value)
                         for name, default in SETTINGS.items()}
        self.source, self.target = None, self.settings['source']
        self.stage, self.message, self.since = 'starting', '', time.time()
        self.caster_ok, self.processes = None, []
        self.last_source, self.surveying, self.notice = self.settings['source'], False, ''
        self.requests = queue.Queue()
        self.lock = threading.Lock()
        self.publisher = self.create_publisher(String, 'rtk/status', 1)
        self.create_subscription(String, 'rtk/select', self.on_select, 1)
        self.create_subscription(String, 'survey_status', self.on_survey_status, 1)
        self.create_timer(1.0, self.publish)
        self.requests.put(self.settings['source'])
        threading.Thread(target=self.worker, daemon=True).start()

    # ------------------------------------------------------------------ requests
    def on_survey_status(self, message):
        try:
            self.surveying = json.loads(message.data).get('mode') == 'autonomous'
        except ValueError:
            pass

    def on_select(self, message):
        source = message.data.strip().lower()
        if source not in SOURCES and source != 'off':
            self.get_logger().warn(f'rtk/select: unknown base "{message.data}" (use vicpos, gs18 or off)')
            return
        if self.surveying:
            self.notice = 'not changed while surveying: pause first'
            self.get_logger().warn(f'rtk/select {source} refused: the rover is surveying')
            return
        self.notice = ''
        self.get_logger().info(f'{"GPS off" if source == "off" else "Switch to " + SOURCES[source]} requested')
        self.requests.put(source)

    def set_stage(self, stage, message=''):
        with self.lock:
            self.stage, self.message, self.since = stage, message, time.time()
        line = f'RTK base {SOURCES.get(self.target, self.target)}: {stage}{": " + message if message else ""}'
        # One call site per severity: rclpy refuses one call site logging at changing severities
        if stage == 'error':
            self.get_logger().error(line)
        else:
            self.get_logger().info(line)

    def worker(self):
        while rclpy.ok():
            try:
                source = self.requests.get(timeout=2.0)
            except queue.Empty:
                self.watch()
                continue
            while not self.requests.empty():          # only the latest request counts
                source = self.requests.get()
            if source == self.source and self.stage == 'running':
                continue
            if source == 'off':
                self.target = 'off'
                self.set_stage('stopping', 'GPS off: stopping the correction chain')
                self.stop_chain()
                self.source = None
                self.set_stage('off', 'GPS off (no corrections, no position)')
                continue
            try:
                self.switch(source)
            except Exception as error:                # keep the switch alive for the next request
                self.set_stage('error', str(error))

    def switch(self, source):
        self.target = source
        self.set_stage('stopping', 'stopping the running correction chain')
        self.stop_chain()
        self.source = None
        # VicPos needs the internet Wi-Fi; the GS18 its own Wi-Fi only over wlan (radio and tcp need neither)
        profile = None
        if self.settings['switch_wifi'] == 'true':
            if source == 'vicpos':
                profile = self.settings['wifi_internet']
            elif self.settings['gs18_link'] == 'wlan':
                profile = self.settings['wifi_gs18']
        if profile and active_wifi(self.settings['wifi_device']) != profile:
            self.set_stage('wifi', f'moving the Wi-Fi to {profile}')
            done = subprocess.run(['sudo', '-n', '/usr/bin/nmcli', 'connection', 'up', profile],
                                  capture_output=True, text=True, timeout=90)
            if done.returncode != 0:
                reason = (done.stderr or done.stdout).strip().splitlines()[-1:] or ['no output']
                if 'password' in reason[0].lower() or 'sudo' in reason[0].lower():
                    reason = ['not permitted: add the sudoers rule for nmcli (FieldGuide, RTK base switch)']
                raise RuntimeError(f'Wi-Fi to {profile} failed: {reason[0]}')
        host, port = ((self.settings['gs18_host'], self.settings['gs18_port']) if source == 'gs18'
                      else self.settings['vicpos_caster'].rsplit(':', 1))
        self.set_stage('connecting', f'waiting for the caster {host}:{port}')
        deadline = time.time() + 30
        self.caster_ok = False
        while time.time() < deadline and not self.caster_ok:
            self.caster_ok = reachable(host, port)
            if not self.caster_ok:
                time.sleep(2)
        commands = chain_commands(source, self.settings['gs18_link'], self.settings.__getitem__)
        self.start_chain(commands)
        self.source = self.last_source = source
        waiting = f'caster {host}:{port} did not answer yet; the bridge keeps trying'
        self.set_stage('running', '' if self.caster_ok else waiting)

    # ------------------------------------------------------------------ processes
    def start_chain(self, commands):
        for name, command in commands:
            process = subprocess.Popen(command, start_new_session=True)
            self.processes.append((name, process))
            time.sleep(1.0)                           # the proxy listens before the bridge connects

    def stop_chain(self):
        for _, process in self.processes:
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        deadline = time.time() + 8
        for _, process in self.processes:
            try:
                process.wait(timeout=max(0.1, deadline - time.time()))
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self.processes = []

    def watch(self):
        """A chain process that died on its own is an error on the dashboard."""
        if self.stage != 'running':
            return
        for name, process in self.processes:
            if process.poll() is not None:
                self.set_stage('error', f'{name} stopped (exit {process.returncode}); select the base again')
                return

    # ------------------------------------------------------------------ status
    def publish(self):
        with self.lock:
            status = {'source': self.source, 'target': self.target, 'stage': self.stage, 'message': self.message,
                      'since': round(self.since, 1), 'caster_ok': self.caster_ok,
                      'wifi': active_wifi(self.settings['wifi_device']),
                      'switch_wifi': self.settings['switch_wifi'] == 'true', 'sources': SOURCES,
                      'running': [name for name, p in self.processes if p.poll() is None],
                      'last': self.last_source, 'notice': self.notice}
        self.publisher.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args)
    # Ctrl+C and SIGTERM both stop the sensors / the chain; SIGINT is set explicitly because a program started
    # in the background inherits it ignored
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = RtkSwitch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_chain()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
