"""Stdlib HTTP server for the gesture editor: JSON API, SSE state stream, meshes.

The front end is the Gesture Editor panel in the Foxglove extension
(alfie_foxglove_extension/src/gestureEditor); this node serves no page of its
own. The same shape as servotool's (alfie_tools/servotool/server/http_server.py).

Cross-origin callers (the Foxglove app) are let in only from
``allowed_origins``. POSTs from any other origin are refused outright: a CORS
preflight alone is not enough, because a page anywhere on the web can send a
text/plain POST without one, and a browser on the LAN would deliver it - and
here that POST moves the arms. There is no authentication: keep it on a
trusted network.
"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

MAX_STREAMS = 6
STREAM_HZ = 10.0


class _Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    server_version = 'gesture_editor'

    @property
    def bridge(self):
        return self.server.bridge

    def log_message(self, fmt, *args):
        if self.server.logger is not None:
            self.server.logger.debug('http %s' % (fmt % args))

    def _origin_allowed(self):
        """The request's Origin if it may read responses, else None."""
        origin = self.headers.get('Origin')
        if not origin or urlparse(origin).netloc == self.headers.get('Host'):
            return None
        allowed = self.server.allowed_origins
        if origin in allowed or '*' in allowed:
            return origin
        if origin not in self.server.refused_origins:
            self.server.refused_origins.add(origin)
            if self.server.logger is not None:
                self.server.logger.warn(
                    f'refusing cross-origin requests from {origin}; add it to the '
                    f'allowed_origins parameter if that is the Foxglove app')
        return None

    def _cors(self):
        origin = self._origin_allowed()
        if origin is not None:
            self.send_header('Access-Control-Allow-Origin', origin)
            self.send_header('Vary', 'Origin')

    def _send(self, code, body, content_type, cache=False):
        self.send_response(code)
        self._cors()
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'max-age=3600' if cache else 'no-store')
        self.end_headers()
        if self.command != 'HEAD':
            self.wfile.write(body)

    def _json(self, payload, code=200):
        self._send(code, json.dumps(payload).encode('utf-8'), 'application/json')

    def _read_json(self):
        try:
            n = int(self.headers.get('Content-Length') or 0)
        except ValueError:
            return None
        if n <= 0:
            return {}
        if n > 4 << 20:
            return None
        try:
            return json.loads(self.rfile.read(n).decode('utf-8'))
        except (ValueError, UnicodeDecodeError):
            return None

    def do_GET(self):  # noqa: N802
        path = unquote(urlparse(self.path).path)
        if path.startswith('/api/'):
            self.bridge.client_seen()        # a panel: wake the ROS side if it sleeps
        try:
            if path == '/api/meta':
                self._json(self.bridge.meta())
            elif path == '/api/state':
                self._json(self.bridge.snapshot())
            elif path == '/api/stream':
                self._stream()
            elif path == '/api/clips':
                self._json(self.bridge.clips())
            elif path.startswith('/api/clips/'):
                self._json(self.bridge.clip(path[len('/api/clips/'):]))
            elif path.startswith('/meshes/'):
                p = self.bridge.mesh_path(path[len('/meshes/'):])
                if p is None:
                    self._json({'ok': False, 'error': 'not found'}, 404)
                else:
                    with open(p, 'rb') as f:
                        self._send(200, f.read(), 'text/plain', cache=True)
            elif path in ('/', '/health'):
                self._json({'ok': True, 'service': 'gesture_editor',
                            'ui': 'the Gesture Editor panel in Foxglove'})
            else:
                self._json({'ok': False, 'error': f'not found: {path}'}, 404)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_HEAD(self):  # noqa: N802
        self.do_GET()

    def do_OPTIONS(self):  # noqa: N802
        """CORS preflight: allowed origins only, and the API's own methods."""
        if self._origin_allowed() is None:
            self._json({'ok': False, 'error': 'origin not allowed'}, 403)
            return
        self.send_response(204)
        self._cors()
        self.send_header('Access-Control-Allow-Methods', 'GET, HEAD, POST, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')
        self.send_header('Access-Control-Max-Age', '600')
        # Chrome's Private Network Access: a public page (app.foxglove.dev)
        # calling a LAN address asks first.
        if self.headers.get('Access-Control-Request-Private-Network') == 'true':
            self.send_header('Access-Control-Allow-Private-Network', 'true')
        self.send_header('Content-Length', '0')
        self.end_headers()

    def do_POST(self):  # noqa: N802
        path = urlparse(self.path).path
        # Browsers send Origin on every POST, so this also stops a foreign page
        # posting text/plain bodies, which skip the CORS preflight.
        origin = self.headers.get('Origin')
        if (origin and urlparse(origin).netloc != self.headers.get('Host')
                and self._origin_allowed() is None):
            self._json({'ok': False, 'error': 'origin not allowed'}, 403)
            return
        self.bridge.client_seen()
        handler = {
            '/api/plan': self.bridge.plan,
            '/api/save': self.bridge.save,
            '/api/delete': self.bridge.delete,
            '/api/heartbeat': lambda _p: self.bridge.heartbeat(),
            '/api/robot': self.bridge.robot_action,
        }.get(path)
        if handler is None:
            self._json({'ok': False, 'error': f'no such endpoint: {path}'}, 404)
            return
        payload = self._read_json()
        if payload is None:
            self._json({'ok': False, 'error': 'body is not valid JSON'}, 400)
            return
        try:
            self._json(handler(payload))
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as e:  # noqa: BLE001 - a bug must not kill the server
            if self.server.logger is not None:
                self.server.logger.error(f'{path} failed: {e!r}')
            self._json({'ok': False, 'error': f'{type(e).__name__}: {e}'}, 500)

    def _stream(self):
        with self.server.lock:
            if self.bridge.streams >= MAX_STREAMS:
                self._json({'ok': False, 'error': 'too many open pages'}, 503)
                return
            self.bridge.streams += 1
        self.close_connection = True
        try:
            self.send_response(200)
            self._cors()
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('X-Accel-Buffering', 'no')     # nginx: pass events straight on
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            nxt = time.monotonic()
            while not self.server.shutting_down:
                self.bridge.client_seen()    # an open stream keeps the ROS side awake
                data = json.dumps(self.bridge.snapshot(), separators=(',', ':'))
                self.wfile.write(f'data: {data}\n\n'.encode('utf-8'))
                self.wfile.flush()
                nxt += 1.0 / STREAM_HZ
                time.sleep(max(0.0, nxt - time.monotonic()))
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            with self.server.lock:
                self.bridge.streams = max(0, self.bridge.streams - 1)


class EditorServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, host, port, bridge, logger=None, allowed_origins=()):
        super().__init__((host, port), _Handler)
        self.bridge, self.logger = bridge, logger
        self.allowed_origins = set(allowed_origins)
        self.refused_origins = set()       # each logged once
        self.lock = threading.Lock()
        self.shutting_down = False

    def stop(self):
        self.shutting_down = True
        self.shutdown()
        self.server_close()
