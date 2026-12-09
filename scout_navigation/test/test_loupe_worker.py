"""LoupeWorker against a fake Loupe: state, the exact Start / Abort messages, errors, long and fragmented frames.

The fake speaks the messages seen from the real Loupe's page (9 Dec 2026), over a real WebSocket on localhost.
"""
import base64
import hashlib
import json
import socket
import struct
import threading
import time

import pytest

from scout_navigation.loupe_worker import LoupeWorker

GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'


def frame(payload, opcode=1, fin=True):
    data = payload.encode() if isinstance(payload, str) else payload
    head = bytes([(0x80 if fin else 0) | opcode])
    if len(data) < 126:
        head += bytes([len(data)])
    elif len(data) < 65536:
        head += bytes([126]) + struct.pack('>H', len(data))
    else:
        head += bytes([127]) + struct.pack('>Q', len(data))
    return head + data


def status_icon(tag, text, top):
    return json.dumps({'event': 'StatusIcon', 'data': {'Val': {
        'Acquire': {'Mode': 'eNormal', 'Text': text, 'TextTop': top, 'Detail': '', 'Tag': tag},
        'Disk Capacity': {'Text': '73%', 'Detail': 'x' * 200}}}})


class FakeLoupe:
    def __init__(self, abort_error=None):
        self.server = socket.socket()
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(('127.0.0.1', 0))
        self.server.listen(1)
        self.port = self.server.getsockname()[1]
        self.received, self.abort_error = [], abort_error
        threading.Thread(target=self.serve, daemon=True).start()

    def read_frame(self, conn):
        def read(n):
            data = b''
            while len(data) < n:
                chunk = conn.recv(n - len(data))
                if not chunk:
                    raise ConnectionError
                data += chunk
            return data
        first, second = read(2)
        length = second & 0x7F
        if length == 126:
            length = struct.unpack('>H', read(2))[0]
        elif length == 127:
            length = struct.unpack('>Q', read(8))[0]
        mask = read(4)
        assert second & 0x80, 'client frames must be masked'
        return bytes(b ^ mask[i % 4] for i, b in enumerate(read(length))).decode()

    def serve(self):
        conn, _ = self.server.accept()
        request = b''
        while b'\r\n\r\n' not in request:
            request += conn.recv(4096)
        key = [line.split(b': ')[1] for line in request.split(b'\r\n')
               if line.lower().startswith(b'sec-websocket-key')][0]
        accept = base64.b64encode(hashlib.sha1(key + GUID.encode()).digest()).decode()
        conn.sendall(f'HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                     f'Sec-WebSocket-Accept: {accept}\r\n\r\n'.encode())
        # A long message (16-bit length), then one split in two fragments, then the state the page would get
        conn.sendall(frame(json.dumps({'event': 'PrjCfg', 'data': 'y' * 300})))
        conn.sendall(frame('{"event": "StatusIcon", "data": {"Val": {"Acq', fin=False) +
                     frame('uire": {"Tag": "Idle", "Text": "Idle", "TextTop": "Next 3"}}}}', opcode=0))
        try:
            while True:
                text = self.read_frame(conn)
                if text == '__ping__':
                    conn.sendall(frame('__pong__'))
                    continue
                message = json.loads(text)
                self.received.append(message)
                if message['event'] == 'Rpc-Get':
                    conn.sendall(frame(status_icon('Idle', 'Idle', 'Next 4')))
                elif message['event'] == 'Rpc-AcquireStart':
                    conn.sendall(frame(json.dumps({'event': message['funcId'], 'data': {}})))
                    conn.sendall(frame(status_icon('Acq', 'Acquiring', 'Station 4') + ' ' * 70000))  # 64-bit length
                elif message['event'] == 'Rpc-AcquireAbort':
                    data = {'Err': self.abort_error} if self.abort_error else {}
                    conn.sendall(frame(json.dumps({'event': message['funcId'], 'data': data})))
                    if not self.abort_error:
                        conn.sendall(frame(status_icon('Idle', 'Idle', 'Next 5')))
        except (ConnectionError, OSError):
            conn.close()


def wait_for(condition, seconds=5.0):
    end = time.time() + seconds
    while time.time() < end:
        if condition():
            return True
        time.sleep(0.05)
    return False


@pytest.fixture
def worker_for():
    workers = []

    def make(loupe):
        worker = LoupeWorker('127.0.0.1', loupe.port, log=lambda message: None)
        worker.start()
        workers.append(worker)
        return worker
    yield make
    for worker in workers:
        worker.stop()


def test_reads_the_state_and_starts_and_stops(worker_for):
    loupe = FakeLoupe()
    worker = worker_for(loupe)
    assert wait_for(lambda: worker.state()['next'] == 'Next 4')
    state = worker.state()
    assert state['connected'] and state['acquiring'] is False and state['tag'] == 'Idle'
    assert worker.acquire_start() == ''
    assert wait_for(lambda: worker.state()['acquiring'] is True)
    start = [m for m in loupe.received if m['event'] == 'Rpc-AcquireStart'][0]
    assert start['data'] == {'Val': False} and start['funcId'].startswith('Rpc-AcquireStart-Func-')
    assert worker.state()['last_command']['ok'] is True
    worker.acquire_abort()
    assert wait_for(lambda: worker.state()['acquiring'] is False and worker.state()['next'] == 'Next 5')
    abort = [m for m in loupe.received if m['event'] == 'Rpc-AcquireAbort'][0]
    assert abort['data'] is None


def test_an_error_from_the_loupe_is_reported(worker_for):
    loupe = FakeLoupe(abort_error='Not acquiring')
    worker = worker_for(loupe)
    assert wait_for(lambda: worker.state()['connected'])
    worker.acquire_abort()
    assert wait_for(lambda: worker.state()['last_command']['ok'] is False)
    assert worker.state()['last_command']['error'] == 'Not acquiring'


def test_without_a_connection_nothing_is_sent():
    worker = LoupeWorker('127.0.0.1', 1, log=lambda message: None)    # nothing listens on port 1
    assert worker.acquire_start() == 'not connected to the Loupe'
    assert worker.state()['last_command']['ok'] is False
