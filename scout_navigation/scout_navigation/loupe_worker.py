"""EM Loupe acquisition over the Loupe's own web protocol: read whether it is acquiring, start and abort.

The Loupe's web page (lighttpd on port 80) talks to the instrument over WebSockets on port 50800. Its "Worker"
channel (/Worker/ws_Worker) carries, as JSON text messages (seen from the page on 9 Dec 2026, Loupe 10013):
    page -> Loupe  {"event": "Rpc-<Function>", "data": <argument>, "funcId": "Rpc-<Function>-Func-<n>"}
                   Rpc-Get {"Structs": ["StatusIcon"]}   the status icons now
                   Rpc-AcquireStart {"Val": false}        the acquire button (Val true after the AcqZone confirm)
                   Rpc-AcquireAbort null                  the acquire button while acquiring
                   "__ping__" every few seconds (the Loupe answers "__pong__")
    Loupe -> page  {"event": "StatusIcon", "data": {"Val": {"Acquire": {"Tag": "Idle" | "Acq", "Text": "Idle",
                   "TextTop": "Next 4", "Mode": ..., "Detail": ...}, "GPS Status": {...}, ...}}}
                   {"event": "<funcId>", "data": {...}}   the answer to a call; {"Err": ...} when it failed
This is the Loupe's private protocol, not a published API: a firmware update may change it, so anything not
understood is reported (state "unknown", last events) rather than guessed.

No WebSocket library is needed (the LattePanda has none): a small RFC 6455 client is included.
"""
import base64
import json
import os
import socket
import struct
import threading
import time

PATH = '/Worker/ws_Worker'


class WebSocket:
    """Minimal WebSocket client: text messages, ping/pong, close. Not thread-safe for sending: use send_lock."""

    def __init__(self, host, port, path, timeout=3.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.send_lock = threading.Lock()
        self.buffer = b''
        key = base64.b64encode(os.urandom(16)).decode()
        request = (f'GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                   f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\nOrigin: http://{host}\r\n\r\n')
        self.sock.sendall(request.encode())
        while b'\r\n\r\n' not in self.buffer:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError('closed during the WebSocket handshake')
            self.buffer += chunk
        head, self.buffer = self.buffer.split(b'\r\n\r\n', 1)
        if b' 101 ' not in head.split(b'\r\n')[0]:
            raise ConnectionError(f'WebSocket refused: {head.splitlines()[0].decode(errors="replace")}')
        self.fragments, self.fragment_opcode = [], None

    def send(self, text, opcode=1):
        payload = text.encode() if isinstance(text, str) else text
        mask = os.urandom(4)
        header = bytes([0x80 | opcode])
        length = len(payload)
        if length < 126:
            header += bytes([0x80 | length])
        elif length < 65536:
            header += bytes([0x80 | 126]) + struct.pack('>H', length)
        else:
            header += bytes([0x80 | 127]) + struct.pack('>Q', length)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        with self.send_lock:
            self.sock.sendall(header + mask + masked)

    def _frame(self):
        """(fin, opcode, payload) of the first complete frame in the buffer, consumed; None while incomplete."""
        buf = self.buffer
        if len(buf) < 2:
            return None
        fin, opcode, length, at = buf[0] & 0x80, buf[0] & 0x0F, buf[1] & 0x7F, 2
        if length == 126:
            if len(buf) < 4:
                return None
            length, at = struct.unpack('>H', buf[2:4])[0], 4
        elif length == 127:
            if len(buf) < 10:
                return None
            length, at = struct.unpack('>Q', buf[2:10])[0], 10
        mask = None
        if buf[1] & 0x80:
            if len(buf) < at + 4:
                return None
            mask, at = buf[at:at + 4], at + 4
        if len(buf) < at + length:
            return None
        payload, self.buffer = buf[at:at + length], buf[at + length:]
        if mask:
            payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        return fin, opcode, payload

    def receive(self):
        """The next text message (str), or None for a binary message; raises socket.timeout when none came.

        Only complete frames are taken from the buffer, so a timeout part-way through a frame loses nothing.
        """
        while True:
            frame = self._frame()
            if frame is None:
                chunk = self.sock.recv(65536)
                if not chunk:
                    raise ConnectionError('the Loupe closed the connection')
                self.buffer += chunk
                continue
            fin, opcode, payload = frame
            if opcode == 8:
                raise ConnectionError('the Loupe closed the connection')
            if opcode == 9:
                self.send(payload, opcode=10)
                continue
            if opcode == 10:
                continue
            if opcode in (1, 2):
                self.fragments, self.fragment_opcode = [payload], opcode
            elif opcode == 0:
                self.fragments.append(payload)
            if not fin:
                continue
            data, kind = b''.join(self.fragments), self.fragment_opcode
            self.fragments, self.fragment_opcode = [], None
            return data.decode(errors='replace') if kind == 1 else None

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


class LoupeWorker:
    """Keeps a connection to the Loupe's Worker channel; state and commands are safe to use from other threads."""

    def __init__(self, host, port=50800, path=PATH, log=print):
        self.host, self.port, self.path, self.log = host, port, path, log
        self.lock = threading.Lock()
        self.connected, self.error = False, ''
        self.acquire = None               # the Loupe's Acquire status icon: Tag, Text, TextTop, Mode, Detail
        self.last_command = None          # {'command', 'ok', 'error', 'at'}
        self.confirm = None               # text of a confirmation the Loupe asks for (e.g. AcqZone), or None
        self.events = []                  # last event names seen, for diagnosis
        self.socket, self.calls, self.call_id = None, {}, 0
        self.running = False
        self.thread = threading.Thread(target=self.run, daemon=True)

    # ------------------------------------------------------------------ public
    def start(self):
        self.running = True
        self.thread.start()

    def stop(self):
        self.running = False
        if self.socket:
            self.socket.close()
        self.thread.join(3.0)

    def state(self):
        """Everything the dashboard needs, as a plain dict."""
        with self.lock:
            acquire = dict(self.acquire) if self.acquire else None
            tag = acquire.get('Tag') if acquire else None
            return {'connected': self.connected, 'error': self.error,
                    'acquiring': tag == 'Acq' if tag in ('Acq', 'Idle') else None, 'tag': tag,
                    'text': acquire.get('Text', '') if acquire else '',
                    'next': acquire.get('TextTop', '') if acquire else '',
                    'detail': acquire.get('Detail', '') if acquire else '',
                    'last_command': dict(self.last_command) if self.last_command else None,
                    'confirm': self.confirm, 'events': list(self.events[-8:])}

    def acquire_start(self, confirmed=False):
        """The Loupe page's acquire button while idle; confirmed answers an AcqZone confirmation."""
        with self.lock:
            self.confirm = None
        return self.call('AcquireStart', {'Val': bool(confirmed)}, 'start')

    def acquire_abort(self):
        """The Loupe page's acquire button while acquiring."""
        return self.call('AcquireAbort', None, 'abort')

    # ------------------------------------------------------------------ protocol
    def call(self, function, data, label=None):
        """Sends Rpc-<function>; returns '' when sent, or why not."""
        with self.lock:
            sock = self.socket if self.connected else None
            self.call_id += 1
            func_id = f'Rpc-{function}-Func-{self.call_id}'
            if label:
                self.calls[func_id] = label
                self.last_command = {'command': label, 'ok': None, 'error': '', 'at': time.time()}
        if sock is None:
            reason = 'not connected to the Loupe'
            if label:
                with self.lock:
                    self.last_command.update(ok=False, error=reason)
            return reason
        try:
            sock.send(json.dumps({'event': f'Rpc-{function}', 'data': data, 'funcId': func_id}))
        except OSError as error:
            if label:
                with self.lock:
                    self.last_command.update(ok=False, error=str(error))
            return str(error)
        return ''

    def handle(self, text):
        if text == '__pong__':
            return
        try:
            message = json.loads(text)
            event, data = message.get('event', ''), message.get('data')
        except (ValueError, AttributeError):
            return
        with self.lock:
            self.events = (self.events + [event])[-20:]
            if event == 'StatusIcon' and isinstance(data, dict) and isinstance(data.get('Val'), dict):
                if 'Acquire' in data['Val']:
                    self.acquire = data['Val']['Acquire']
            base = event[:-len('_Yield')] if event.endswith('_Yield') else event
            if base in self.calls:
                label = self.calls.pop(base) if not event.endswith('_Yield') else self.calls[base]
                error = data.get('Err') if isinstance(data, dict) else None
                if label and self.last_command and self.last_command['command'] == label:
                    self.last_command.update(ok=not error, error=str(error) if error else '')
            # A confirmation the page would show as a dialog (AcqZone: acquiring outside the planned zone)
            if 'AcqZone' in text and self.confirm is None:
                self.confirm = (json.dumps(data)[:200] if data is not None else 'The Loupe asks to confirm (AcqZone)')

    def run(self):
        while self.running:
            try:
                sock = WebSocket(self.host, self.port, self.path)
            except (OSError, ConnectionError) as error:
                with self.lock:
                    self.connected, self.error = False, f'cannot connect: {error}'
                time.sleep(3.0)
                continue
            sock.sock.settimeout(1.0)
            with self.lock:
                self.socket, self.connected, self.error = sock, True, ''
            self.log(f'Loupe Worker channel connected ({self.host}:{self.port})')
            self.call('Get', {'Structs': ['StatusIcon']})
            last_ping = time.time()
            try:
                while self.running:
                    if time.time() - last_ping > 5.0:
                        sock.send('__ping__')
                        last_ping = time.time()
                    try:
                        text = sock.receive()
                    except socket.timeout:
                        continue
                    if text is not None:
                        self.handle(text)
            except (OSError, ConnectionError) as error:
                with self.lock:
                    self.error = str(error)
            finally:
                sock.close()
                with self.lock:
                    self.connected, self.socket = False, None
            if self.running:
                self.log(f'Loupe Worker channel lost: {self.error}; reconnecting')
                time.sleep(2.0)
