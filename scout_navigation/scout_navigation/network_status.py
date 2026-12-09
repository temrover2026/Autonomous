"""Network status for the dashboard: is the LattePanda on Tailscale, which Wi-Fi, is the Ethernet cable in.

Every 3 s it reads `tailscale status --json` (no sudo needed), the connection active on the Wi-Fi device and the
Ethernet carrier, and publishes network/status (std_msgs/String, JSON) for the dashboard's Tailscale pill:
    tailscale: "online"   Tailscale running and reaching its network (the laptop can use the Tailscale address)
               "offline"  running but not reaching it: no internet (e.g. the Wi-Fi is on the GS18)
               "off"      not running, logged out, or not installed
"""
import json
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def tailscale_state(status):
    """(state, ip, name) from `tailscale status --json` output (a dict), or ('off', '', '') when it is None."""
    if not status:
        return 'off', '', ''
    me = status.get('Self') or {}
    ips = me.get('TailscaleIPs') or ['']
    name = (me.get('DNSName') or '').split('.')[0]
    if status.get('BackendState') != 'Running':
        return 'off', ips[0], name
    return ('online' if me.get('Online') else 'offline'), ips[0], name


def run(command):
    try:
        done = subprocess.run(command, capture_output=True, text=True, timeout=4)
        return done.stdout if done.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


class NetworkStatus(Node):
    def __init__(self):
        super().__init__('network_status')
        self.wifi_device = self.declare_parameter('wifi_device', 'wlo1').value
        self.ethernet_device = self.declare_parameter('ethernet_device', 'enp1s0').value
        self.publisher = self.create_publisher(String, 'network/status', 1)
        self.create_timer(3.0, self.publish)
        self.publish()

    def publish(self):
        raw = run(['tailscale', 'status', '--json'])
        try:
            status = json.loads(raw) if raw else None
        except ValueError:
            status = None
        state, ip, name = tailscale_state(status)
        wifi = ''
        for line in (run(['nmcli', '-t', '-f', 'NAME,DEVICE', 'connection', 'show', '--active']) or '').splitlines():
            connection, _, device = line.rpartition(':')
            if device == self.wifi_device:
                wifi = connection.replace('\\:', ':')
        try:
            with open(f'/sys/class/net/{self.ethernet_device}/carrier') as file:
                cable = file.read().strip() == '1'
        except OSError:
            cable = False
        self.publisher.publish(String(data=json.dumps(
            {'tailscale': state, 'tailscale_ip': ip, 'tailscale_name': name, 'wifi': wifi, 'ethernet_cable': cable})))


def main(args=None):
    rclpy.init(args=args)
    node = NetworkStatus()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
