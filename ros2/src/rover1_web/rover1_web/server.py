"""rover1 web page: live camera, drive and camera tilt from a browser.

  ros2 run rover1_web web_teleop            (or: ros2 launch rover1_web web.launch.py)
  then open http://<jetson address>:8080 on a phone or PC on the same network.

HTTP, standard library only (no extra pip packages):
  GET  /              the page (static/index.html)
  GET  /stream.mjpg   camera as MJPEG (multipart/x-mixed-replace), works in an <img> tag
  GET  /snapshot.jpg  one frame
  GET  /api/status    JSON: battery, tilt, camera state, whether a drive command is active
  POST /api/drive     JSON {"x": forward -1..1, "z": turn left -1..1, "speed": 0..1}
  POST /api/stop      stop now
  POST /api/tilt      JSON {"deg": angle} absolute, or {"step": +-deg} relative

Safety: the page sends /api/drive about 10 times a second while you hold a control. If nothing arrives
for `deadman_s` (0.4 s: page closed, wifi dropped, phone locked) this node publishes one zero Twist and
then stays quiet, so the gamepad teleop keeps working when the page is idle. diff_drive_controller's
own cmd_vel_timeout (0.5 s) and the ESP32 watchdog (0.3 s) are the next layers.

Camera: gst-launch-1.0 runs nvarguscamerasrc -> nvvidconv (flip-method=2, the camera is mounted upside
down) -> jpegenc -> multipartmux on stdout, and this node parses the frames. The pipeline only runs
while someone is watching (it stops 5 s after the last viewer leaves), so it doesn't hold the camera
for other programs.
"""
import json
import os
import signal
import socket
import subprocess
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import rclpy.executors
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32

BOUNDARY = 'rover1frame'


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Camera:
    """Runs a GStreamer pipeline on demand and keeps the newest JPEG frame."""

    def __init__(self, logger, mode, width, height, fps, skip_frames, idle_stop_s):
        self.log = logger
        self.mode = mode
        self.width, self.height, self.fps = width, height, fps
        self.skip_frames = skip_frames
        self.idle_stop_s = idle_stop_s
        self.cond = threading.Condition()
        self.frame = None        # newest JPEG bytes
        self.frame_id = 0
        self.viewers = 0
        self.last_wanted = 0.0
        self.proc = None
        self.state = 'off' if mode != 'none' else 'disabled'
        self.measured_fps = 0.0
        self._stop = False
        if mode != 'none':
            threading.Thread(target=self._supervise, daemon=True).start()

    def pipeline(self):
        w, h, f = self.width, self.height, self.fps
        out = (f'videorate drop-only=true ! video/x-raw,framerate={f}/1 ! '
               f'jpegenc quality=75 ! multipartmux boundary={BOUNDARY} ! fdsink fd=1')
        if self.mode == 'test':
            return f'videotestsrc is-live=true pattern=ball ! videoconvert ! videoscale ! video/x-raw,width={w},height={h} ! {out}'
        # IMX219: 1640x1232 is the full field of view (2x2 binned); 1280x720 and 1920x1080 are crops.
        # Mounted upside down -> flip-method=2 (rotate 180). wbmode=1 = auto white balance.
        # nvvidconv does the flip and the scaling on the GPU.
        return ('nvarguscamerasrc sensor-id=0 wbmode=1 ! '
                'video/x-raw(memory:NVMM),width=1640,height=1232,framerate=30/1 ! '
                f'nvvidconv flip-method=2 ! video/x-raw,format=I420,width={w},height={h} ! {out}')

    # viewers ---------------------------------------------------------------------------------------
    def want(self):
        with self.cond:
            self.last_wanted = time.monotonic()

    def add_viewer(self, n):
        with self.cond:
            self.viewers += n
            self.last_wanted = time.monotonic()

    def wait_frame(self, last_id, timeout):
        """Returns (id, jpeg) of a frame newer than last_id, or (last_id, None) on timeout."""
        with self.cond:
            self.cond.wait_for(lambda: (self.frame is not None and self.frame_id != last_id) or self._stop, timeout)
            if self.frame_id != last_id and self.frame is not None:
                return self.frame_id, self.frame
            return last_id, None

    # pipeline --------------------------------------------------------------------------------------
    def _wanted(self):
        with self.cond:
            return self.viewers > 0 or time.monotonic() - self.last_wanted < self.idle_stop_s

    def _supervise(self):
        failures = 0
        while not self._stop:
            if not self._wanted():
                self.state = 'off'
                time.sleep(0.2)
                continue
            started = time.monotonic()
            self._run_once()
            if self._stop:
                break
            # a pipeline that died quickly is a failure; back off so nvargus-daemon can recover
            failures = failures + 1 if time.monotonic() - started < 10 else 0
            if self._wanted():
                delay = min(10.0, 1.0 * failures)
                self.state = 'restarting'
                self.log.warn(f'Camera pipeline stopped, restarting in {delay:.0f} s')
                time.sleep(delay)

    def _run_once(self):
        cmd = ['gst-launch-1.0', '-q', '-e'] + self.pipeline().split()
        self.log.info('Starting camera: ' + ' '.join(cmd))
        self.state = 'starting'
        try:
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
        except OSError as e:
            self.log.error(f'Cannot start gst-launch-1.0: {e}')
            self.state = 'error'
            return
        threading.Thread(target=self._log_stderr, args=(self.proc,), daemon=True).start()
        stdout = self.proc.stdout
        n = 0
        t0, count = time.monotonic(), 0
        try:
            while not self._stop:
                jpeg = self._read_part(stdout)
                if jpeg is None:
                    break
                n += 1
                if n <= self.skip_frames:   # the first frames are dark / wrong colour
                    continue
                with self.cond:
                    self.frame = jpeg
                    self.frame_id += 1
                    self.cond.notify_all()
                self.state = 'on'
                count += 1
                now = time.monotonic()
                if now - t0 >= 2.0:
                    self.measured_fps = count / (now - t0)
                    t0, count = now, 0
                if not self._wanted():
                    self.log.info('No viewers, stopping camera')
                    break
        finally:
            self._kill()
            self.measured_fps = 0.0
            with self.cond:
                self.frame = None
                self.cond.notify_all()

    @staticmethod
    def _read_part(f):
        """Reads one multipartmux part; returns the JPEG bytes or None at EOF."""
        length = None
        while True:                       # headers, up to the blank line
            line = f.readline()
            if not line:
                return None
            line = line.strip()
            if not line:
                if length is not None:
                    break
                continue                  # blank line before the boundary
            if line.lower().startswith(b'content-length:'):
                length = int(line.split(b':', 1)[1])
        data = b''
        while len(data) < length:
            chunk = f.read(length - len(data))
            if not chunk:
                return None
            data += chunk
        return data

    def _log_stderr(self, proc):
        for line in proc.stderr:
            text = line.decode(errors='replace').rstrip()
            if text:
                self.log.warn('gst: ' + text)

    def _kill(self):
        p, self.proc = self.proc, None
        if p is None or p.poll() is not None:
            return
        p.send_signal(signal.SIGINT)      # -e: lets nvarguscamerasrc close the camera cleanly
        try:
            p.wait(timeout=3)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()

    def shutdown(self):
        self._stop = True
        with self.cond:
            self.cond.notify_all()
        self._kill()


class WebTeleop(Node):
    def __init__(self):
        super().__init__('rover1_web')
        dyn = ParameterDescriptor(dynamic_typing=True)
        p = {}
        for name, default in [('port', 8080), ('camera', 'argus'), ('width', 640), ('height', 480),
                              ('fps', 15), ('skip_frames', 10), ('max_linear', 0.30), ('max_angular', 2.0),
                              ('deadman_s', 0.4), ('publish_hz', 20.0), ('tilt_min', -30.0),
                              ('tilt_max', 40.0), ('cmd_vel_topic', '/cmd_vel'),
                              ('tilt_topic', '/camera_tilt')]:
            p[name] = self.declare_parameter(name, default, dyn).value
        self.port = int(p['port'])
        self.max_linear = float(p['max_linear'])
        self.max_angular = float(p['max_angular'])
        self.deadman_s = float(p['deadman_s'])
        self.tilt_min, self.tilt_max = float(p['tilt_min']), float(p['tilt_max'])

        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0)          # m/s, rad/s
        self.cmd_time = 0.0            # monotonic time of the last /api/drive
        self.driving = False           # we published non-stale commands since the last stop
        self.tilt_target = 0.0
        self.tilt_reported = None      # from /camera_tilt/state (what the ESP32 accepted)
        self.battery = None

        self.cmd_pub = self.create_publisher(Twist, p['cmd_vel_topic'], 10)
        self.tilt_pub = self.create_publisher(Float32, p['tilt_topic'], 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float32, p['tilt_topic'] + '/state', self._on_tilt_state, latched)
        self.create_subscription(BatteryState, '/battery_state', self._on_battery, 10)
        self.create_timer(1.0 / float(p['publish_hz']), self._publish_cmd)

        self.camera = Camera(self.get_logger(), str(p['camera']), int(p['width']), int(p['height']),
                             int(p['fps']), int(p['skip_frames']), idle_stop_s=5.0)

    # ROS --------------------------------------------------------------------------------------------
    def _on_tilt_state(self, msg):
        with self.lock:
            self.tilt_reported = msg.data
            self.tilt_target = msg.data

    def _on_battery(self, msg):
        with self.lock:
            self.battery = {
                'voltage': round(msg.voltage, 2),
                'percent': None if msg.percentage != msg.percentage else round(msg.percentage * 100),
                'present': msg.present,
                'critical': msg.power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_DEAD,
                'age': 0.0,
                '_t': time.monotonic(),
            }

    def _publish_cmd(self):
        with self.lock:
            fresh = time.monotonic() - self.cmd_time < self.deadman_s
            lin, ang = self.cmd if fresh else (0.0, 0.0)
            send = fresh or self.driving
            self.driving = fresh and (lin != 0.0 or ang != 0.0)
        if send:                      # when idle, stay quiet so the gamepad can drive
            t = Twist()
            t.linear.x, t.angular.z = lin, ang
            self.cmd_pub.publish(t)

    # API --------------------------------------------------------------------------------------------
    def drive(self, x, z, speed):
        speed = clamp(speed, 0.0, 1.0)
        lin = clamp(x, -1.0, 1.0) * speed * self.max_linear
        ang = clamp(z, -1.0, 1.0) * speed * self.max_angular
        with self.lock:
            self.cmd = (lin, ang)
            self.cmd_time = time.monotonic()
            if lin or ang:
                self.driving = True

    def stop(self):
        with self.lock:
            self.cmd = (0.0, 0.0)
            self.cmd_time = time.monotonic()
        self.cmd_pub.publish(Twist())

    def tilt(self, deg=None, step=None):
        with self.lock:
            base = self.tilt_target
            target = clamp(float(deg) if deg is not None else base + float(step), self.tilt_min, self.tilt_max)
            self.tilt_target = target
        self.tilt_pub.publish(Float32(data=float(target)))
        return target

    def status(self):
        with self.lock:
            bat = dict(self.battery) if self.battery else None
            if bat:
                bat['age'] = round(time.monotonic() - bat.pop('_t'), 1)
            return {
                'battery': bat,
                'tilt': {'target': self.tilt_target, 'reported': self.tilt_reported,
                         'min': self.tilt_min, 'max': self.tilt_max},
                'drive': {'active': time.monotonic() - self.cmd_time < self.deadman_s,
                          'linear': round(self.cmd[0], 3), 'angular': round(self.cmd[1], 3),
                          'max_linear': self.max_linear, 'max_angular': self.max_angular},
                'camera': {'state': self.camera.state, 'fps': round(self.camera.measured_fps, 1),
                           'viewers': self.camera.viewers},
                'cmd_vel_subscribers': self.cmd_pub.get_subscription_count(),
                'tilt_subscribers': self.tilt_pub.get_subscription_count(),
            }


def local_urls(port):
    """http://<ip>:<port>/ for each IPv4 address of this machine (looked up now: DHCP may change them)."""
    ips = []
    try:
        out = subprocess.run(['hostname', '-I'], capture_output=True, text=True, timeout=2).stdout
        ips = [a for a in out.split() if '.' in a and not a.startswith(('127.', '172.17.'))]
    except (OSError, subprocess.SubprocessError):
        pass
    if not ips:  # fall back to the address of the default route
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect(('10.255.255.255', 1))  # UDP connect sends nothing
                ips = [s.getsockname()[0]]
        except OSError:
            pass
    urls = [f'http://{ip}:{port}/' for ip in ips]
    urls.append(f'http://{socket.gethostname()}.local:{port}/')
    return urls


def make_handler(node, index_path):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):   # keep the console quiet; errors still go to the ROS log
            pass

        def _send(self, code, body, ctype='application/json'):
            if isinstance(body, (dict, list)):
                body = json.dumps(body).encode()
            elif isinstance(body, str):
                body = body.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split('?', 1)[0]
            if path in ('/', '/index.html'):
                try:
                    with open(index_path, 'rb') as f:
                        self._send(200, f.read(), 'text/html; charset=utf-8')
                except OSError:
                    self._send(500, 'index.html not found', 'text/plain')
            elif path == '/api/status':
                self._send(200, node.status())
            elif path == '/snapshot.jpg':
                self._snapshot()
            elif path == '/stream.mjpg':
                self._stream()
            else:
                self._send(404, 'not found', 'text/plain')

        def do_POST(self):
            path = self.path.split('?', 1)[0]
            try:
                n = int(self.headers.get('Content-Length') or 0)
                data = json.loads(self.rfile.read(n) or b'{}') if n else {}
            except (ValueError, json.JSONDecodeError):
                self._send(400, {'error': 'bad JSON'})
                return
            try:
                if path == '/api/drive':
                    node.drive(float(data.get('x', 0)), float(data.get('z', 0)), float(data.get('speed', 0.5)))
                    self._send(200, {'ok': True})
                elif path == '/api/stop':
                    node.stop()
                    self._send(200, {'ok': True})
                elif path == '/api/tilt':
                    if 'deg' in data:
                        t = node.tilt(deg=data['deg'])
                    else:
                        t = node.tilt(step=data.get('step', 0))
                    self._send(200, {'ok': True, 'target': t})
                else:
                    self._send(404, {'error': 'not found'})
            except (TypeError, ValueError) as e:
                self._send(400, {'error': str(e)})

        def _snapshot(self):
            cam = node.camera
            if cam.mode == 'none':
                self._send(404, 'camera disabled', 'text/plain')
                return
            cam.want()
            _, jpeg = cam.wait_frame(-1, 8.0)
            if jpeg is None:
                self._send(503, 'no camera frame', 'text/plain')
            else:
                self._send(200, jpeg, 'image/jpeg')

        def _stream(self):
            cam = node.camera
            if cam.mode == 'none':
                self._send(404, 'camera disabled', 'text/plain')
                return
            self.send_response(200)
            self.send_header('Content-Type', f'multipart/x-mixed-replace; boundary={BOUNDARY}')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            self.close_connection = True
            cam.add_viewer(1)
            last = 0
            try:
                while True:
                    last, jpeg = cam.wait_frame(last, 2.0)
                    if jpeg is None:
                        continue
                    self.wfile.write(
                        f'--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n\r\n'.encode()
                        + jpeg + b'\r\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                pass
            finally:
                cam.add_viewer(-1)

    return Handler


def main():
    rclpy.init()
    node = WebTeleop()
    index_path = os.path.join(get_package_share_directory('rover1_web'), 'static', 'index.html')
    server = ThreadingHTTPServer(('0.0.0.0', node.port), make_handler(node, index_path))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    log = node.get_logger()
    log.info(f'rover1 web page is up (camera: {node.camera.mode}). Open one of these on a phone or PC:')
    for url in local_urls(node.port):
        log.info(f'    {url}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.stop()
        except Exception:  # the context may already be shut down by Ctrl+C
            pass
        node.camera.shutdown()
        server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
