"""Tiny dependency-free web server for the live dashboard (no ROS imports – testable alone).

  GET  /             dashboard page
  GET  /config       robot geometry (JSON)
  GET  /events       Server-Sent Events stream of the robot state (~15 Hz)
  GET  /camera.mjpg  MJPEG camera stream
  POST /cmd          {"v": m/s, "w": rad/s}  – joystick teleop (dead-man: must repeat < 0.4 s)
  POST /estop        {"on": true|false}
"""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class SharedState:
    def __init__(self, config):
        self.lock = threading.Lock()
        self.config = config
        self.data = {}
        self.jpeg = None
        self.jpeg_seq = 0
        self.cmd = (0.0, 0.0)
        self.cmd_time = 0.0
        self.estop = False
        self.cond = threading.Condition()

    def update(self, **kw):
        with self.lock:
            self.data.update(kw)

    def snapshot(self):
        with self.lock:
            d = dict(self.data)
        d['estop'] = self.estop
        d['server_time'] = time.time()
        return d

    def set_jpeg(self, data):
        with self.cond:
            self.jpeg = data
            self.jpeg_seq += 1
            self.cond.notify_all()

    def set_cmd(self, v, w):
        with self.lock:
            self.cmd = (float(v), float(w))
            self.cmd_time = time.monotonic()


def make_handler(state: SharedState, web_dir: str, rate_hz: float, teleop_enabled: bool):
    period = 1.0 / rate_hz

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *_):
            pass

        def _send(self, code, body, ctype='application/json'):
            if isinstance(body, str):
                body = body.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split('?')[0]
            if path in ('/', '/index.html'):
                with open(os.path.join(web_dir, 'index.html'), 'rb') as f:
                    self._send(200, f.read(), 'text/html; charset=utf-8')
            elif path == '/config':
                cfg = dict(state.config)
                cfg['teleop'] = teleop_enabled
                self._send(200, json.dumps(cfg))
            elif path == '/events':
                self._events()
            elif path == '/camera.mjpg':
                self._mjpeg()
            else:
                self._send(404, '{"error":"not found"}')

        def do_POST(self):
            n = int(self.headers.get('Content-Length', 0) or 0)
            try:
                body = json.loads(self.rfile.read(n) or b'{}')
            except ValueError:
                return self._send(400, '{"error":"bad json"}')
            if self.path == '/cmd':
                if not teleop_enabled:
                    return self._send(403, '{"error":"teleop disabled"}')
                state.set_cmd(body.get('v', 0.0), body.get('w', 0.0))
                self._send(200, '{"ok":true}')
            elif self.path == '/estop':
                state.estop = bool(body.get('on', True))
                if state.estop:
                    state.set_cmd(0.0, 0.0)
                self._send(200, json.dumps({'estop': state.estop}))
            else:
                self._send(404, '{"error":"not found"}')

        def _events(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            try:
                while True:
                    payload = json.dumps(state.snapshot(), separators=(',', ':'))
                    self.wfile.write(f'data: {payload}\n\n'.encode())
                    self.wfile.flush()
                    time.sleep(period)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def _mjpeg(self):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            last = -1
            try:
                while True:
                    with state.cond:
                        state.cond.wait_for(lambda: state.jpeg_seq != last, timeout=2.0)
                        if state.jpeg is None or state.jpeg_seq == last:
                            continue
                        jpg, last = state.jpeg, state.jpeg_seq
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n')
                    self.wfile.write(f'Content-Length: {len(jpg)}\r\n\r\n'.encode())
                    self.wfile.write(jpg)
                    self.wfile.write(b'\r\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

    return Handler


def start_server(state, web_dir, host='0.0.0.0', port=8080, rate_hz=15.0, teleop=True):
    server = ThreadingHTTPServer((host, port), make_handler(state, web_dir, rate_hz, teleop))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def system_stats():
    """CPU temperature / load / memory of the Pi (works on any Linux)."""
    out = {}
    try:
        with open('/sys/class/thermal/thermal_zone0/temp') as f:
            out['cpu_temp'] = int(f.read()) / 1000.0
    except Exception:
        out['cpu_temp'] = None
    try:
        out['load'] = os.getloadavg()[0] / (os.cpu_count() or 1)
    except Exception:
        out['load'] = None
    try:
        mem = {}
        with open('/proc/meminfo') as f:
            for line in f:
                k, v = line.split(':')
                mem[k] = int(v.split()[0])
        out['mem'] = 1.0 - mem['MemAvailable'] / mem['MemTotal']
    except Exception:
        out['mem'] = None
    return out
