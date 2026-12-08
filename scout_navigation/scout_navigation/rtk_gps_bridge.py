#!/usr/bin/env python3
"""
RTK GPS bridge for the LG290P.

One process owns the GPS serial port. It
  - finds the right /dev/ttyACM* port by itself (looks for valid NMEA),
  - serves the module's NMEA to local TCP clients (nmea_tcpclient_driver),
  - pulls RTCM corrections from ONE source and writes them to the module:
      ntrip  : an NTRIP caster (VicPOS, or a caster your GS18 base pushes to)
      tcp    : raw RTCM stream straight from the GS18 base over a network
      serial : a UHF radio modem receiving the GS18's internal radio
  - writes a small status file that the dashboard reads.

Credentials are never in this file (spec R1): the caster user name and password come from the
environment, RTK_USER and RTK_PASSWORD, or from an env file given with --env-file, e.g.
      ~/.config/tem-rover/rtk-gs18.env     (chmod 600)
          RTK_USER=<caster user>
          RTK_PASSWORD=<caster password>
--user/--password on the command line still override them.

field.launch.py starts this bridge for rtk:=gs18 (rtk:=vicpos keeps the team's original bridge).
Run by hand (GS18 base's own NTRIP caster over its WLAN; rover Wi-Fi joined to GS18_xxxxxxx):
      python3 -m scout_navigation.rtk_gps_bridge --env-file ~/.config/tem-rover/rtk-gs18.env \
          --ntrip-v1 --ntrip-host 192.168.251.2 --ntrip-port 2101 --mount TR
Run (VicPOS, needs internet on the rover):
      python3 -m scout_navigation.rtk_gps_bridge --env-file ~/.config/tem-rover/rtk-vicpos.env \
          --ntrip-v1 --ntrip-host gnss.vicpos.com.au --ntrip-port 2020 --mount RTXNet-RTCM32
Run (GS18 base via UHF radio on the rover):
      python3 -m scout_navigation.rtk_gps_bridge --source serial \
          --radio-port /dev/serial/by-id/<your-radio> --radio-baud 38400
Run (GS18 base streaming raw RTCM over TCP, e.g. on a shared hotspot):
      python3 -m scout_navigation.rtk_gps_bridge --source tcp --rtcm-host 192.168.x.x --rtcm-port 5000
Then: ros2 run nmea_navsat_driver nmea_tcpclient_driver --ros-args \
        -p ip:=127.0.0.1 -p port:=12345 -r fix:=/gps/fix

The GS18 base must transmit RTCM 3.x (MSM4 or MSM7 + 1005/1006), not Leica 4G:
the LG290P cannot decode Leica's proprietary format.
"""
import argparse
import base64
import glob
import json
import os
import socket
import sys
import threading
import time

import serial

BAUD = 460800

# Only used until the module has its own position (the caster wants a position
# before it sends corrections). Roughly Parkville, Melbourne.
FALLBACK_POS = (-37.7985, 144.9606, 45.0)

sys.stdout.reconfigure(line_buffering=True)


def nmea_checksum(body):
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return '%02X' % cs


def nmea_valid(line):
    if not line.startswith('$') or '*' not in line:
        return False
    body, _, cs = line[1:].partition('*')
    cs = cs.strip()
    return len(cs) == 2 and nmea_checksum(body) == cs.upper()


def parse_gga(line):
    """Return a dict for a GGA sentence, else None."""
    body = line[1:].partition('*')[0]
    f = body.split(',')
    if len(f) < 15 or not f[0].endswith('GGA'):
        return None
    try:
        return {
            'quality': int(f[6]) if f[6] else 0,
            'sats': int(f[7]) if f[7] else 0,
            'hdop': float(f[8]) if f[8] else None,
            'age': float(f[13]) if f[13] else None,
            'has_pos': bool(f[2] and f[4]),
        }
    except ValueError:
        return None


def make_gga(lat, lon, alt):
    def dm(value, width):
        value = abs(value)
        deg = int(value)
        return '%0*d%08.5f' % (width, deg, (value - deg) * 60.0)
    body = 'GPGGA,%s.00,%s,%s,%s,%s,1,12,1.0,%.1f,M,0.0,M,,' % (
        time.strftime('%H%M%S', time.gmtime()),
        dm(lat, 2), 'N' if lat >= 0 else 'S',
        dm(lon, 3), 'E' if lon >= 0 else 'W',
        alt)
    return '$%s*%s' % (body, nmea_checksum(body))


class State:
    def __init__(self):
        self.ser = None
        self.ser_lock = threading.Lock()
        self.port = None
        self.last_nmea = 0.0
        self.gga = None
        self.gga_line = None
        self.ntrip_connected = False
        self.ntrip_bytes = 0
        self.ntrip_last = 0.0
        self.ntrip_msg = ''
        self.corr_source = 'ntrip'
        self.clients = []
        self.clients_lock = threading.Lock()


S = State()


def find_port(forced=None, exclude=()):
    """Return the first /dev/ttyACM* that outputs valid NMEA."""
    if forced:
        return forced
    skip = {os.path.realpath(p) for p in exclude if p}
    for path in sorted(glob.glob('/dev/ttyACM*')):
        if os.path.realpath(path) in skip:
            continue  # never grab the radio's port
        try:
            with serial.Serial(path, BAUD, timeout=0.3) as s:
                buf = b''
                end = time.time() + 2.0
                while time.time() < end:
                    buf += s.read(512)
                    for raw in buf.split(b'\n')[:-1]:
                        if nmea_valid(raw.decode('ascii', 'ignore').strip()):
                            return path
        except (serial.SerialException, OSError):
            continue
    return None


def broadcast(data):
    with S.clients_lock:
        for c in list(S.clients):
            try:
                c.sendall(data)
            except OSError:
                S.clients.remove(c)
                try:
                    c.close()
                except OSError:
                    pass


def read_nmea(ser):
    buf = b''
    while True:
        data = ser.read(4096)
        if not data:
            continue
        buf += data
        if len(buf) > 65536:
            buf = b''
        while b'\n' in buf:
            raw, buf = buf.split(b'\n', 1)
            line = raw.decode('ascii', 'ignore').strip()
            if not nmea_valid(line):
                continue
            S.last_nmea = time.time()
            gga = parse_gga(line)
            if gga:
                S.gga = gga
                if gga['has_pos'] and gga['quality'] > 0:
                    S.gga_line = line
            broadcast((line + '\n').encode('ascii'))


def serial_loop(forced, exclude=()):
    while True:
        port = find_port(forced, exclude)
        if not port:
            S.port = None
            time.sleep(2)
            continue
        try:
            ser = serial.Serial(port, BAUD, timeout=1)
        except (serial.SerialException, OSError) as e:
            print('[serial] cannot open %s: %s' % (port, e))
            time.sleep(2)
            continue
        with S.ser_lock:
            S.ser = ser
        S.port = port
        print('[serial] using', port)
        try:
            read_nmea(ser)
        except (serial.SerialException, OSError) as e:
            print('[serial] lost port:', e)
        finally:
            with S.ser_lock:
                S.ser = None
            S.port = None
            S.gga = None
            S.gga_line = None
            try:
                ser.close()
            except Exception:
                pass
        time.sleep(1)


def write_module(data):
    with S.ser_lock:
        if S.ser is not None:
            try:
                S.ser.write(data)
            except (serial.SerialException, OSError):
                pass


def tcp_server(port):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        srv.bind(('127.0.0.1', port))
    except OSError as e:
        print('[tcp] cannot bind port %d: %s' % (port, e))
        os._exit(1)
    srv.listen(5)
    print('[tcp] serving NMEA on 127.0.0.1:%d' % port)
    while True:
        conn, addr = srv.accept()
        conn.settimeout(1.0)
        with S.clients_lock:
            S.clients.append(conn)
        print('[tcp] client connected:', addr)


def ntrip_loop(a):
    auth = base64.b64encode(('%s:%s' % (a.user, a.password)).encode()).decode()
    while True:
        sock = None
        try:
            S.ntrip_msg = 'connecting'
            print('[ntrip] connecting to %s:%d/%s' % (a.ntrip_host, a.ntrip_port, a.mount))
            sock = socket.create_connection((a.ntrip_host, a.ntrip_port), timeout=10)
            if a.ntrip_v1:
                # NTRIP v1 (e.g. Leica GS18 built-in caster): HTTP/1.0, no v2 headers.
                req = ('GET /%s HTTP/1.0\r\n'
                       'User-Agent: NTRIP PythonBridge/2.0\r\n'
                       'Authorization: Basic %s\r\n\r\n' % (a.mount, auth))
            else:
                req = ('GET /%s HTTP/1.1\r\n'
                       'Host: %s\r\n'
                       'Ntrip-Version: Ntrip/2.0\r\n'
                       'User-Agent: NTRIP PythonBridge/2.0\r\n'
                       'Authorization: Basic %s\r\n'
                       'Connection: close\r\n\r\n' % (a.mount, a.ntrip_host, auth))
            sock.sendall(req.encode())
            resp = b''
            while True:
                chunk = sock.recv(1024)
                if not chunk:
                    raise ConnectionError('caster closed during handshake')
                resp += chunk
                if resp.startswith(b'ICY') and b'\r\n' in resp:
                    break
                if b'\r\n\r\n' in resp:
                    break
                if len(resp) > 16384:
                    raise ConnectionError('bad handshake')
            if resp.startswith(b'ICY 200'):
                first, _, rest = resp.partition(b'\r\n')
            else:
                head, _, rest = resp.partition(b'\r\n\r\n')
                first = head.split(b'\r\n')[0]
                if not (first.startswith(b'HTTP/') and b' 200' in first):
                    raise ConnectionError('caster said: ' + first.decode('ascii', 'ignore'))
            S.ntrip_connected = True
            S.ntrip_msg = 'connected'
            print('[ntrip] connected:', first.decode('ascii', 'ignore'))
            if rest:
                S.ntrip_bytes += len(rest)
                S.ntrip_last = time.time()
                write_module(rest)
            sock.settimeout(1.0)
            last_gga = 0.0
            last_data = time.time()
            last_report = time.time()
            while True:
                now = time.time()
                if now - last_gga >= a.gga_interval:
                    gga = S.gga_line or make_gga(*FALLBACK_POS)
                    sock.sendall((gga + '\r\n').encode())
                    last_gga = now
                try:
                    data = sock.recv(4096)
                    if not data:
                        raise ConnectionError('caster closed the connection')
                    last_data = time.time()
                    S.ntrip_last = last_data
                    S.ntrip_bytes += len(data)
                    write_module(data)
                except socket.timeout:
                    pass
                if time.time() - last_data > 30:
                    raise ConnectionError('no data for 30 s')
                if now - last_report >= 10:
                    print('[ntrip] %d bytes received so far' % S.ntrip_bytes)
                    last_report = now
        except Exception as e:
            S.ntrip_msg = str(e)
            print('[ntrip] %s, retrying in 5 s' % e)
            time.sleep(5)
        finally:
            S.ntrip_connected = False
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass


def feed_corrections(data):
    """Count correction bytes for the dashboard and pass them to the module."""
    S.ntrip_bytes += len(data)
    S.ntrip_last = time.time()
    write_module(data)


def tcp_rtcm_loop(a):
    """Raw RTCM over TCP straight from the GS18 base (no NTRIP handshake)."""
    while True:
        sock = None
        try:
            S.ntrip_msg = 'connecting'
            print('[rtcm-tcp] connecting to %s:%d' % (a.rtcm_host, a.rtcm_port))
            sock = socket.create_connection((a.rtcm_host, a.rtcm_port), timeout=10)
            sock.settimeout(1.0)
            S.ntrip_connected = True
            S.ntrip_msg = 'connected'
            print('[rtcm-tcp] connected')
            last_data = time.time()
            last_report = time.time()
            while True:
                try:
                    data = sock.recv(4096)
                    if not data:
                        raise ConnectionError('base closed the connection')
                    last_data = time.time()
                    feed_corrections(data)
                except socket.timeout:
                    pass
                now = time.time()
                if now - last_data > 30:
                    raise ConnectionError('no data for 30 s')
                if now - last_report >= 10:
                    print('[rtcm-tcp] %d bytes received so far' % S.ntrip_bytes)
                    last_report = now
        except Exception as e:
            S.ntrip_msg = str(e)
            print('[rtcm-tcp] %s, retrying in 5 s' % e)
            time.sleep(5)
        finally:
            S.ntrip_connected = False
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass


def radio_loop(a):
    """RTCM from a UHF radio modem receiving the GS18's internal radio."""
    while True:
        try:
            S.ntrip_msg = 'opening radio'
            print('[radio] opening %s @ %d' % (a.radio_port, a.radio_baud))
            with serial.Serial(a.radio_port, a.radio_baud, timeout=1) as r:
                S.ntrip_connected = True
                S.ntrip_msg = 'radio open, waiting for data'
                last_data = time.time()
                last_report = time.time()
                while True:
                    data = r.read(4096)
                    now = time.time()
                    if data:
                        last_data = now
                        feed_corrections(data)
                        S.ntrip_msg = 'receiving'
                    elif now - last_data > 30:
                        # Port is fine; the base is off, out of range or on another channel.
                        S.ntrip_msg = 'no radio data for %d s' % (now - last_data)
                    if now - last_report >= 10:
                        print('[radio] %d bytes received so far (%s)' % (S.ntrip_bytes, S.ntrip_msg))
                        last_report = now
        except (serial.SerialException, OSError) as e:
            S.ntrip_msg = 'radio: %s' % e
            print('[radio] %s, retrying in 5 s' % e)
            time.sleep(5)
        finally:
            S.ntrip_connected = False


def status_writer(path):
    tmp = path + '.tmp'
    while True:
        now = time.time()
        gga = S.gga or {}
        st = {
            'ts': now,
            'port': S.port,
            'nmea_ok': (now - S.last_nmea) < 3.0,
            'fix_quality': gga.get('quality'),
            'has_pos': gga.get('has_pos'),
            'sats': gga.get('sats'),
            'hdop': gga.get('hdop'),
            'corr_age': gga.get('age'),
            'ntrip_connected': S.ntrip_connected,
            'ntrip_bytes': S.ntrip_bytes,
            'ntrip_data_age': (now - S.ntrip_last) if S.ntrip_last else None,
            'ntrip_msg': S.ntrip_msg,
            'corr_source': S.corr_source,
        }
        try:
            with open(tmp, 'w') as f:
                json.dump(st, f)
            os.replace(tmp, path)
        except OSError:
            pass
        time.sleep(1)


def load_env_file(path):
    """KEY=VALUE lines (# comments and blank lines skipped) into the environment.

    Variables already set in the environment win, so a one-off `RTK_PASSWORD=... ros2 launch` works.
    """
    path = os.path.expanduser(path)
    try:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#') or '=' not in line:
                    continue
                key, _, value = line.partition('=')
                os.environ.setdefault(key.strip(), value.strip().strip('"').strip("'"))
    except OSError as e:
        print('[config] cannot read env file %s: %s' % (path, e))


def main():
    # --env-file is read first so the credentials in it become the defaults below
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument('--env-file')
    known, _ = pre.parse_known_args()
    if known.env_file:
        load_env_file(known.env_file)

    ap = argparse.ArgumentParser(description='RTK GPS bridge')
    ap.add_argument('--env-file', help='KEY=VALUE file with RTK_USER and RTK_PASSWORD (chmod 600)')
    ap.add_argument('--port', help='force a serial port instead of auto-detecting')
    ap.add_argument('--tcp-port', type=int, default=12345)
    ap.add_argument('--ntrip-host', default='gnss.vicpos.com.au')
    ap.add_argument('--ntrip-port', type=int, default=2020)
    ap.add_argument('--mount', default='GDA2020-RTCM3')
    # Credentials: environment / env file only, never literals in the code (spec R1)
    ap.add_argument('--user', default=os.environ.get('RTK_USER', ''))
    ap.add_argument('--password', default=os.environ.get('RTK_PASSWORD', ''))
    ap.add_argument('--gga-interval', type=float, default=10.0)
    ap.add_argument('--ntrip-v1', action='store_true',
                    help='use NTRIP v1 requests (needed for the Leica GS18 built-in caster)')
    ap.add_argument('--status-file', default='/dev/shm/rtk_status.json')
    # Correction source
    ap.add_argument('--source', choices=('ntrip', 'tcp', 'serial'), default='ntrip',
                    help='ntrip = caster (default), tcp = raw RTCM from GS18, '
                         'serial = UHF radio modem')
    ap.add_argument('--rtcm-host', help='GS18 base IP for --source tcp')
    ap.add_argument('--rtcm-port', type=int, default=5000)
    ap.add_argument('--radio-port', help='radio modem serial port for --source serial '
                                         '(use /dev/serial/by-id/... so it never moves)')
    ap.add_argument('--radio-baud', type=int, default=38400)
    a = ap.parse_args()

    if a.source == 'tcp' and not a.rtcm_host:
        ap.error('--source tcp needs --rtcm-host')
    if a.source == 'serial' and not a.radio_port:
        ap.error('--source serial needs --radio-port')
    if a.source == 'ntrip' and not a.user:
        print('[config] no caster user name: set RTK_USER/RTK_PASSWORD or pass --env-file '
              '(the caster will refuse the connection)')
    S.corr_source = a.source

    corr = {'ntrip': ntrip_loop, 'tcp': tcp_rtcm_loop, 'serial': radio_loop}[a.source]
    exclude = (a.radio_port,) if a.source == 'serial' else ()
    for target, args in ((tcp_server, (a.tcp_port,)),
                         (status_writer, (a.status_file,)),
                         (serial_loop, (a.port, exclude)),
                         (corr, (a,))):
        threading.Thread(target=target, args=args, daemon=True).start()
    print('RTK bridge running (corrections: %s). Ctrl+C to stop.' % a.source)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            os.remove(a.status_file)
        except OSError:
            pass


if __name__ == '__main__':
    main()
