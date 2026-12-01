"""Thread-safe state shared between a data backend (ROS or demo) and the Qt GUI."""
import math
import os
import threading
import time
from collections import deque

DEFAULT_GEOMETRY = dict(wheel_radius=0.0325, wheel_width=0.026, wheelbase=0.170, track=0.165,
                        max_steer=0.45, max_speed=0.35, chassis_length=0.27, chassis_width=0.12,
                        lidar_x=0.04, lidar_yaw=math.pi)


def load_geometry():
    g = dict(DEFAULT_GEOMETRY)
    candidates = [os.path.join(os.path.dirname(__file__), '..', '..', 'config', 'geometry.yaml')]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.insert(0, os.path.join(get_package_share_directory('ackermann_bot'),
                                          'config', 'geometry.yaml'))
    except Exception:
        pass
    for path in candidates:
        try:
            import yaml
            with open(path) as f:
                g.update({k: v for k, v in yaml.safe_load(f).items() if isinstance(v, (int, float))})
            break
        except Exception:
            continue
    return g


class RateMeter:
    def __init__(self, window=2.0):
        self.window = window
        self.t = deque()

    def tick(self):
        now = time.monotonic()
        self.t.append(now)
        while self.t and now - self.t[0] > self.window:
            self.t.popleft()

    def hz(self):
        now = time.monotonic()
        while self.t and now - self.t[0] > self.window:
            self.t.popleft()
        return len(self.t) / self.window


class RobotState:
    """Latest value of everything the GUI shows.  Backends call update(); GUI calls snapshot()."""

    TOPICS = ('odom', 'joint_states', 'imu', 'scan', 'map', 'camera', 'battery', 'tf', 'plan')

    def __init__(self):
        self._lock = threading.Lock()
        self._d = {
            'pose': None,          # (x, y, yaw) of base_footprint in the display frame
            'frame': 'odom',       # 'map' when SLAM provides map→odom
            'odom': None,          # dict x y yaw v w
            'wheels': None,        # dict steer fl_steer fr_steer rl rr fl fr rl_vel rr_vel
            'imu': None,           # dict roll pitch yaw (deg) gz ax ay az
            'scan': None,          # dict angles(list) ranges(list) seq
            'map': None,           # dict w h res ox oy data(bytes/np) seq
            'camera': None,        # dict kind('rgb'|'jpeg') w h data seq
            'battery': None,       # dict v pct
            'debug': None,         # dict v_target duty_l duty_r
            'plan': None,          # list[(x, y)]
            'cmd': (0.0, 0.0),
        }
        self.rates = {k: RateMeter() for k in self.TOPICS}
        self.trail = deque(maxlen=6000)
        self.history = deque(maxlen=600)      # (t, v_target, v_meas, w_odom, w_imu)
        self.estop = False
        self.seq = {'scan': 0, 'map': 0, 'camera': 0}

    def update(self, key, value, rate=None):
        with self._lock:
            if key in self.seq:
                self.seq[key] += 1
                if isinstance(value, dict):
                    value['seq'] = self.seq[key]
            self._d[key] = value
        r = rate or key
        if r in self.rates:
            self.rates[r].tick()

    def set_pose(self, x, y, yaw, frame):
        with self._lock:
            self._d['pose'] = (x, y, yaw)
            self._d['frame'] = frame
            last = self.trail[-1] if self.trail else None
            if last is None or math.hypot(x - last[0], y - last[1]) > 0.02:
                self.trail.append((x, y))
        self.rates['tf'].tick()

    def push_history(self):
        with self._lock:
            o, d, i = self._d['odom'], self._d['debug'], self._d['imu']
            if o is None:
                return
            vt = d['v_target'] if d else self._d['cmd'][0]
            self.history.append((time.monotonic(), vt, o['v'], o['w'], i['gz'] if i else None))

    def snapshot(self):
        with self._lock:
            s = dict(self._d)
            s['trail'] = list(self.trail)
            s['history'] = list(self.history)
        s['rates'] = {k: r.hz() for k, r in self.rates.items()}
        s['estop'] = self.estop
        return s

    def clear_trail(self):
        with self._lock:
            self.trail.clear()
