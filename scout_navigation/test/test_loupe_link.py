import http.server
import threading
import urllib.request

from scout_navigation.loupe_link import Forwarder, probe, read_config


class Page(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        body = f'loupe page {self.path}'.encode()
        self.send_response(200)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


def test_forwarder_passes_http_through():
    server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Page)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    forwarder = Forwarder('127.0.0.1', server.server_address[1], 0, bind='127.0.0.1')
    assert forwarder.start()
    port = forwarder.server.sockets[0].getsockname()[1]
    try:
        for path in ('/', '/data/run1.csv'):
            with urllib.request.urlopen(f'http://127.0.0.1:{port}{path}', timeout=5) as reply:
                assert reply.read().decode() == f'loupe page {path}'
        assert probe('127.0.0.1', server.server_address[1]) is not None
    finally:
        forwarder.stop()
        server.shutdown()


def test_probe_closed_port():
    assert probe('127.0.0.1', 1, timeout=0.5) is None


def test_read_config(tmp_path):
    conf = tmp_path / 'loupe.conf'
    conf.write_text('# comment\nLOUPE_HOST=10.1.1.50\nLOUPE_PORT="8080"\nLOUPE_SCHEME=http\n')
    assert read_config(str(conf)) == {'LOUPE_HOST': '10.1.1.50', 'LOUPE_PORT': '8080', 'LOUPE_SCHEME': 'http'}
    assert read_config(str(tmp_path / 'missing.conf')) == {}
