"""rtk_gps_bridge end to end, no hardware: a fake LG290P on a pseudo-terminal and a fake GS18 NTRIP v1 caster."""
import base64
import os
import pty
import socket
import subprocess
import sys
import threading
import time
import tty

GGA_BODY = 'GPGGA,010203.00,3747.9100,S,14457.6360,E,4,30,0.5,40.0,M,0.0,M,1.0,0000'
RTCM = bytes([0xD3, 0x00, 0x13]) + bytes(range(19)) + b'\x01\x02\x03'


def gga_line():
    checksum = 0
    for character in GGA_BODY:
        checksum ^= ord(character)
    return ('$%s*%02X\r\n' % (GGA_BODY, checksum)).encode()


def free_port():
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        return probe.getsockname()[1]


def test_gs18_profile_end_to_end(tmp_path):
    # Fake receiver: the bridge opens the pty's slave side as its "serial port"
    master, slave = pty.openpty()
    tty.setraw(slave)
    # Fake GS18 caster: records the request, answers like the GS18 (ICY 200 OK) and streams RTCM
    caster = socket.socket()
    caster.bind(('127.0.0.1', 0))
    caster.listen(1)
    request = {}

    def serve():
        connection, _ = caster.accept()
        data = b''
        while b'\r\n\r\n' not in data:
            data += connection.recv(1024)
        request['text'] = data.decode()
        try:
            connection.sendall(b'ICY 200 OK\r\n')
            for _ in range(20):
                connection.sendall(RTCM)
                time.sleep(0.1)
            time.sleep(3)
        except OSError:
            pass                                    # The test stopped the bridge first
        connection.close()
    threading.Thread(target=serve, daemon=True).start()

    env_file = tmp_path / 'rtk-gs18.env'
    env_file.write_text('# GS18 caster login\nRTK_USER=rover-test\nRTK_PASSWORD="test-pass"\n')
    nmea_port = free_port()
    environment = {k: v for k, v in os.environ.items() if not k.startswith('RTK_')}
    environment['PYTHONPATH'] = os.path.join(os.path.dirname(__file__), '..') + os.pathsep + environment.get(
        'PYTHONPATH', '')
    bridge = subprocess.Popen(
        [sys.executable, '-m', 'scout_navigation.rtk_gps_bridge', '--port', os.ttyname(slave),
         '--tcp-port', str(nmea_port), '--status-file', str(tmp_path / 'status.json'),
         '--env-file', str(env_file), '--ntrip-v1', '--ntrip-host', '127.0.0.1',
         '--ntrip-port', str(caster.getsockname()[1]), '--mount', 'TR'],
        env=environment, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    try:
        # Receiver -> bridge -> NMEA TCP (what nmea_tcpclient_driver reads)
        client = None
        for _ in range(50):
            try:
                client = socket.create_connection(('127.0.0.1', nmea_port), timeout=2)
                break
            except OSError:
                time.sleep(0.1)
        assert client is not None, 'NMEA TCP server did not start'
        time.sleep(0.3)
        received_nmea = b''
        for _ in range(10):
            os.write(master, gga_line())
            try:
                received_nmea += client.recv(4096)
            except socket.timeout:
                pass
            if GGA_BODY.encode() in received_nmea:
                break
        assert GGA_BODY.encode() in received_nmea

        # Caster -> bridge -> receiver: the RTCM bytes must arrive intact
        corrections = b''
        end = time.time() + 6
        while time.time() < end and RTCM * 3 not in corrections:
            os.set_blocking(master, False)
            try:
                corrections += os.read(master, 4096)
            except BlockingIOError:
                time.sleep(0.05)
        assert RTCM * 3 in corrections

        # NTRIP v1 request with the login from the env file, nothing NTRIP 2.0
        text = request['text']
        assert text.startswith('GET /TR HTTP/1.0\r\n')
        assert 'Ntrip-Version' not in text
        assert 'Authorization: Basic ' + base64.b64encode(b'rover-test:test-pass').decode() in text
    finally:
        bridge.terminate()
        output = bridge.communicate(timeout=5)[0].decode()
        os.close(master)
        os.close(slave)
        caster.close()
    assert '[ntrip] connected: ICY 200 OK' in output, output
