"""EM Loupe link: reach the Loupe instrument's own web dashboard through the LattePanda.

The Loupe is cabled to the LattePanda's Ethernet (through the switch with the laptop and the Picos) and serves
its dashboard on its own address (10.x.x.x). The laptop usually reaches the LattePanda some other way (Tailscale,
Wi-Fi, the cable), so this node forwards a port on the LattePanda straight to the Loupe:

    http://<lattepanda>:8090/   ->   http://<loupe address>:<loupe port>/

It forwards plain TCP, so everything the page does (HTTP, websockets, downloads) passes through unchanged.
The Loupe's page (lighttpd, port 80) opens its live connections (websockets /Worker and /Project) on port
50800 of whatever address the browser used, so that port is forwarded too, under the same number
(extra_ports / LOUPE_EXTRA_PORTS); without it the page loads but stays empty.
It also checks every 2 s that the Loupe answers and publishes loupe/status (std_msgs/String, JSON) for the
rover dashboard's Loupe pill, which links to the forwarded page.

Acquisition: it keeps a connection to the Loupe's Worker channel (loupe_worker.LoupeWorker) and reports whether the
Loupe is acquiring (loupe/status "acq"); "start", "start_confirmed" (after an AcqZone confirmation) or "stop" on
loupe/acquire press the Loupe's acquire button as its own page does (the dashboard's Loupe Start / Stop).
Messages the Loupe shows (e.g. "Timing is not Locked, Acquire aborted") are in loupe/status "acq" too.

Plots: the dashboard asks for one of the Data page's plots on loupe/plot_select ({"name": "ImgProfAll", "x": w,
"y": h}, repeated every few seconds while it is shown; "off" stops) and gets each new image of it on loupe/plot
(sensor_msgs/CompressedImage, png, frame_id = the plot name). Without a request for 15 s the stream stops.

Where the Loupe is comes from ~/.config/tem-rover/loupe.conf, written by loupe_setup.sh (LOUPE_HOST,
LOUPE_PORT, LOUPE_SCHEME, LOUPE_EXTRA_PORTS), or from the parameters, which win when set.
"""
import asyncio
import json
import os
import socket
import threading
import time

CONFIG = '~/.config/tem-rover/loupe.conf'


def read_config(path=CONFIG):
    """KEY=value lines (shell style, # comments) -> dict; {} when the file is missing."""
    values = {}
    try:
        with open(os.path.expanduser(path)) as f:
            for line in f:
                line = line.strip()
                if line and not line.startswith('#') and '=' in line:
                    key, value = line.split('=', 1)
                    values[key.strip()] = value.strip().strip('"\'')
    except OSError:
        pass
    return values


def probe(host, port, timeout=1.0):
    """Round-trip time in ms of a TCP connect to host:port, or None when it does not answer."""
    start = time.monotonic()
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return (time.monotonic() - start) * 1000.0
    except OSError:
        return None


class Forwarder:
    """Plain TCP forwarding from listen_port on this machine to host:port, in its own thread."""

    def __init__(self, host, port, listen_port, bind='0.0.0.0'):
        self.host, self.port, self.listen_port, self.bind = host, port, listen_port, bind
        self.clients = 0
        self.error = None
        self.loop = asyncio.new_event_loop()
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def start(self):
        self.thread.start()
        self.ready.wait(5.0)
        return self.error is None

    def run(self):
        asyncio.set_event_loop(self.loop)
        try:
            self.server = self.loop.run_until_complete(
                asyncio.start_server(self.handle, self.bind, self.listen_port, reuse_address=True))
        except OSError as error:
            self.error = str(error)
            self.ready.set()
            return
        self.ready.set()
        self.loop.run_forever()

    async def handle(self, client_reader, client_writer):
        try:
            loupe_reader, loupe_writer = await asyncio.wait_for(
                asyncio.open_connection(self.host, self.port), timeout=3.0)
        except (OSError, asyncio.TimeoutError):
            client_writer.close()
            return
        self.clients += 1
        try:
            await asyncio.gather(self.pipe(client_reader, loupe_writer), self.pipe(loupe_reader, client_writer))
        finally:
            self.clients -= 1

    @staticmethod
    async def pipe(reader, writer):
        try:
            while True:
                data = await reader.read(65536)
                if not data:
                    break
                writer.write(data)
                await writer.drain()
        except (ConnectionError, OSError):
            pass
        finally:
            try:
                writer.close()
            except (ConnectionError, OSError, RuntimeError):
                pass

    def stop(self):
        if self.loop.is_running():
            self.loop.call_soon_threadsafe(self.server.close)
            self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(2.0)


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    from .loupe_worker import LoupePlots, LoupeWorker

    class LoupeLink(Node):
        def __init__(self):
            super().__init__('loupe_link')
            config_path = self.declare_parameter('config', CONFIG).value
            config = read_config(config_path)
            self.host = self.declare_parameter('host', '').value or config.get('LOUPE_HOST', '')
            # Connect by the saved address: the Loupe's mDNS name stops resolving at times (9 Dec) while its
            # address still answers; the name only finds the Loupe again when the address stops answering
            self.name = self.host
            address = config.get('LOUPE_ADDRESS', '')
            if address and not self.declare_parameter('use_name', False).value:
                self.host = address
            self.port = int(self.declare_parameter('port', 0).value or config.get('LOUPE_PORT', 80))
            self.scheme = self.declare_parameter('scheme', '').value or config.get('LOUPE_SCHEME', 'http')
            self.listen_port = int(self.declare_parameter('listen_port', 8090).value)
            extra = self.declare_parameter('extra_ports', '').value or config.get('LOUPE_EXTRA_PORTS', '50800')
            self.extra_ports = [int(p) for p in str(extra).replace(',', ' ').split()]
            self.publisher = self.create_publisher(String, 'loupe/status', 1)
            self.forwarders, self.latency, self.last_seen = [], None, None
            if not self.host:
                self.get_logger().warn(f'Loupe not set up: no LOUPE_HOST in {config_path}. Run loupe_setup.sh')
            else:
                # The page on listen_port; the page's websocket ports under their own numbers
                for listen, target in [(self.listen_port, self.port)] + [(p, p) for p in self.extra_ports]:
                    forwarder = Forwarder(self.host, target, listen)
                    self.forwarders.append(forwarder)
                    if forwarder.start():
                        self.get_logger().info(f'Forwarding port {listen} -> {self.host}:{target}')
                    else:
                        self.get_logger().error(f'Cannot listen on port {listen}: {forwarder.error}')
                self.get_logger().info(f'Loupe dashboard: {self.scheme}://<this machine>:{self.listen_port}/')
            self.forwarder = self.forwarders[0] if self.forwarders else None
            # Acquisition state and Start / Stop over the Loupe's own Worker channel (straight to the Loupe)
            self.worker, self.plots = None, None
            worker_port = int(self.declare_parameter('worker_port', 50800).value)
            if self.host:
                self.worker = LoupeWorker(self.host, worker_port, log=self.get_logger().info)
                self.worker.start()
                self.plots = LoupePlots(self.host, worker_port, log=self.get_logger().info)
                self.plots.start()
            self.create_subscription(String, 'loupe/acquire', self.on_acquire, 10)
            # The Data page's plots, streamed only while the dashboard shows one
            self.plot_publisher = self.create_publisher(CompressedImage, 'loupe/plot', 1)
            self.create_subscription(String, 'loupe/plot_select', self.on_plot_select, 10)
            self.plot_name, self.plot_asked, self.plot_sent = None, 0.0, 0.0
            self.create_timer(0.25, self.publish_plot)
            self.checking = threading.Lock()
            self.create_timer(2.0, self.check)
            self.check()

        def on_acquire(self, message):
            command = message.data.strip().lower()
            if self.worker is None:
                self.get_logger().warn('loupe/acquire ignored: the Loupe is not set up')
                return
            if command == 'start':
                reason = self.worker.acquire_start()
            elif command == 'start_confirmed':
                reason = self.worker.acquire_start(confirmed=True)
            elif command in ('stop', 'abort'):
                reason = self.worker.acquire_abort()
            else:
                self.get_logger().warn(f'loupe/acquire: "{message.data}" not understood (start, stop)')
                return
            self.get_logger().info(f'Loupe acquisition {command}: {reason or "sent"}')

        def on_plot_select(self, message):
            if self.plots is None:
                return
            text = message.data.strip()
            if text.lower() == 'off':
                self.plot_name = None
                self.plots.select(None)
                return
            try:
                request = json.loads(text)
                name, width, height = str(request['name']), int(request.get('x', 900)), int(request.get('y', 600))
            except (ValueError, KeyError, TypeError):
                self.get_logger().warn(f'loupe/plot_select: "{text}" not understood')
                return
            if not name.startswith('Img'):
                return
            self.plot_asked = time.time()
            if name != self.plot_name:
                self.plot_name, self.plot_sent = name, 0.0
            self.plots.select(name, width, height)

        def publish_plot(self):
            if self.plots is None or self.plot_name is None:
                return
            if time.time() - self.plot_asked > 15.0:          # nobody looking: stop the stream
                self.plot_name = None
                self.plots.select(None)
                return
            latest = self.plots.latest(self.plot_name)
            if latest is None or latest[1] <= self.plot_sent:
                return
            self.plot_sent = latest[1]
            message = CompressedImage()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self.plot_name
            message.format = 'png'
            message.data = latest[0]
            self.plot_publisher.publish(message)

        def check(self):
            # The probe can take up to 1 s; run it beside the executor so status publishing never stalls
            if self.host and self.checking.acquire(blocking=False):
                threading.Thread(target=self.probe_now, daemon=True).start()
            self.publish()

        def probe_now(self):
            try:
                self.latency = probe(self.host, self.port)
                if self.latency is not None:
                    self.last_seen = time.time()
                elif self.name and self.name != self.host:
                    self.find_again()
            finally:
                self.checking.release()

        def find_again(self):
            """The address stopped answering: look the Loupe up by name (it may have a new 169.254 address)."""
            try:
                found = socket.getaddrinfo(self.name, self.port, socket.AF_INET)[0][4][0]
            except (OSError, IndexError):
                return
            if found != self.host and probe(found, self.port) is not None:
                self.get_logger().info(f'Loupe found again by name {self.name}: {self.host} -> {found}')
                self.host = found
                for forwarder in self.forwarders:
                    forwarder.host = found
                if self.worker:
                    self.worker.host = found

        def publish(self):
            status = {
                'configured': bool(self.host), 'host': self.host, 'name': self.name, 'port': self.port,
                'scheme': self.scheme,
                'reachable': self.latency is not None,
                'latency_ms': round(self.latency, 1) if self.latency is not None else None,
                'last_seen': self.last_seen, 'proxy_port': self.listen_port,
                'proxy_ok': bool(self.forwarders) and all(f.error is None for f in self.forwarders),
                'proxy_error': '; '.join(f'port {f.listen_port}: {f.error}'
                                         for f in self.forwarders if f.error) or None,
                'clients': sum(f.clients for f in self.forwarders), 'extra_ports': self.extra_ports,
                'acq': self.worker.state() if self.worker else None,
                'plot': {'name': self.plot_name, 'connected': bool(self.plots and self.plots.connected),
                         'age': round(time.time() - self.plot_sent, 1) if self.plot_sent else None},
            }
            self.publisher.publish(String(data=json.dumps(status)))

    rclpy.init(args=args)
    node = LoupeLink()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for forwarder in node.forwarders:
            forwarder.stop()
        if node.worker:
            node.worker.stop()
        if node.plots:
            node.plots.select(None)
            node.plots.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
