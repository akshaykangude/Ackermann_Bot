"""Self-contained simulator so the Control Center runs without ROS (python3 -m ... --demo).

Simulates the Ackermann kinematics, a 360° LiDAR (ray casting), live occupancy-grid mapping
(log-odds, like SLAM Toolbox's output), IMU, battery and a pseudo-3D camera image.
"""
import math
import random
import threading
import time

import numpy as np

from ackermann_bot import kinematics as K
from ackermann_bot.gui.model import RobotState, load_geometry

# room: outer walls + internal walls + boxes (segments x1 y1 x2 y2)
_WALLS = [(-3, -2.5, 3, -2.5), (3, -2.5, 3, 2.5), (3, 2.5, -3, 2.5), (-3, 2.5, -3, -2.5),
          (-0.6, -2.5, -0.6, -0.4), (1.2, 2.5, 1.2, 0.6), (1.2, 0.6, 2.0, 0.6)]


def _box(cx, cy, sx, sy):
    x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


for b in ((-2.0, 1.4, 0.5, 0.4), (2.2, -1.5, 0.6, 0.6), (0.4, -1.3, 0.3, 0.3), (-1.8, -1.6, 0.4, 0.4)):
    _WALLS += _box(*b)
SEG = np.array(_WALLS, dtype=float)
SEG_COL = np.array([[200, 205, 210]] * 4 + [[70, 120, 200]] * 3 + [[220, 140, 60]] * 4 +
                   [[80, 180, 110]] * 4 + [[200, 70, 80]] * 4 + [[160, 110, 220]] * 4, dtype=float)


def raycast(ox, oy, angles, rmax=12.0):
    """Distance and segment index for every ray (vectorised N×M)."""
    dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]
    x1, y1, x2, y2 = SEG[:, 0], SEG[:, 1], SEG[:, 2], SEG[:, 3]
    ex, ey = x2 - x1, y2 - y1
    den = dx * ey - dy * ex
    with np.errstate(divide='ignore', invalid='ignore'):
        t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
        u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
    ok = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
    t = np.where(ok, t, np.inf)
    idx = np.argmin(t, axis=1)
    d = t[np.arange(len(angles)), idx]
    return np.minimum(d, rmax), idx


class DemoBackend:
    name = 'DEMO'

    def __init__(self, log=print):
        self.state = RobotState()
        self.log = log
        self.g = load_geometry()
        self.x, self.y, self.yaw = -2.2, 0.0, 0.0
        self.v = self.delta = 0.0
        self.pos = [0.0] * 4
        self.cmd, self.cmd_t = (0.0, 0.0), 0.0
        self.goal = None
        self.running = False
        # occupancy grid (log-odds)
        self.res, self.ox, self.oy = 0.05, -3.6, -3.1
        self.W, self.H = int(7.2 / self.res), int(6.2 / self.res)
        self.lo = np.zeros((self.H, self.W), np.float32)
        self.battery = 12.4

    # ── lifecycle ──
    def start(self):
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()
        self.log('DEMO backend: simulated robot exploring a room – drive with WASD or '
                 'right-click-drag a goal on the map')

    def stop(self):
        self.running = False

    def snapshot(self):
        return self.state.snapshot()

    # ── commands (same API as RosBackend) ──
    def send_cmd(self, v, w):
        if not self.state.estop:
            self.cmd, self.cmd_t = (v, w), time.monotonic()
            self.goal = None
            self.state.update('cmd', (v, w))

    def set_estop(self, on):
        self.state.estop = bool(on)
        self.goal = None
        self.log('E-STOP ' + ('LATCHED' if on else 'released'))

    def send_goal(self, x, y, yaw):
        self.goal = (x, y, yaw)
        self.state.update('plan', [(self.x, self.y), (x, y)])
        self.log(f'goal → ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)')

    def set_initial_pose(self, x, y, yaw):
        self.x, self.y, self.yaw = x, y, yaw
        self.log(f'initial pose → ({x:.2f}, {y:.2f})')

    def save_map(self, path):
        import os
        path = os.path.expanduser(path)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        occ = self._occ()
        img = np.where(occ < 0, 205, np.where(occ > 50, 0, 254)).astype(np.uint8)[::-1]
        with open(path + '.pgm', 'wb') as f:
            f.write(f'P5\n{self.W} {self.H}\n255\n'.encode() + img.tobytes())
        with open(path + '.yaml', 'w') as f:
            f.write(f'image: {os.path.basename(path)}.pgm\nmode: trinary\nresolution: {self.res}\n'
                    f'origin: [{self.ox}, {self.oy}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n'
                    'free_thresh: 0.25\n')
        self.log(f'map saved → {path}.pgm / .yaml')

    def clear_trail(self):
        self.state.clear_trail()

    def topics(self):
        return [('/cmd_vel', 'geometry_msgs/msg/Twist'), ('/odom', 'nav_msgs/msg/Odometry'),
                ('/scan', 'sensor_msgs/msg/LaserScan'), ('/imu', 'sensor_msgs/msg/Imu'),
                ('/map', 'nav_msgs/msg/OccupancyGrid'), ('/joint_states', 'sensor_msgs/msg/JointState'),
                ('/camera/image_raw', 'sensor_msgs/msg/Image'),
                ('/battery_state', 'sensor_msgs/msg/BatteryState')]

    def set_echo(self, topic, type_name):
        self._echo = topic

    def echo(self):
        s = self.state.snapshot()
        t = getattr(self, '_echo', '')
        o = s['odom'] or {}
        txt = {'/odom': f"pose:\n  x: {o.get('x', 0):.3f}\n  y: {o.get('y', 0):.3f}\n"
                        f"  yaw: {o.get('yaw', 0):.3f}\ntwist:\n  linear.x: {o.get('v', 0):.3f}\n"
                        f"  angular.z: {o.get('w', 0):.3f}",
               '/imu': '\n'.join(f'{k}: {v:.3f}' for k, v in (s['imu'] or {}).items()),
               '/battery_state': '\n'.join(f'{k}: {v:.3f}' for k, v in (s['battery'] or {}).items()
                                           if isinstance(v, float))}.get(t, f'{t}: (demo – live in ROS mode)')
        return 20.0, txt

    # ── simulation ──
    def _autopilot(self, ranges, angles):
        now = time.monotonic()
        wrapped = np.arctan2(np.sin(angles), np.cos(angles))
        ahead = ranges[np.abs(wrapped) < math.radians(20)].min()
        if now < getattr(self, 'recover_until', 0.0):
            return -0.15, self.recover_w                  # reverse while swinging the nose
        if ahead < 0.32 or getattr(self, 'bumped', False):
            self.bumped = False
            left = ranges[(wrapped > 0.3) & (wrapped < 1.6)].mean()
            right = ranges[(wrapped < -0.3) & (wrapped > -1.6)].mean()
            # reversing with the wheels turned swings the FRONT toward the more open side
            self.recover_w = 0.9 if left > right else -0.9
            self.recover_until = now + 1.6
            return -0.15, self.recover_w
        if self.goal:
            gx, gy, _ = self.goal
            dist = math.hypot(gx - self.x, gy - self.y)
            if dist < 0.15:
                self.goal = None
                self.state.update('plan', None)
                self.log('goal reached')
                return 0.0, 0.0
            err = math.atan2(gy - self.y, gx - self.x) - self.yaw
            err = math.atan2(math.sin(err), math.cos(err))
            v = 0.22 if abs(err) < 2.2 else -0.15
            return v, 2.0 * math.sin(err) * abs(v) / 0.3
        # wander: steer toward the most open direction in the front ±70°
        front = np.abs(np.arctan2(np.sin(angles), np.cos(angles))) < math.radians(70)
        a, r = angles[front], ranges[front]
        score = np.convolve(r, np.ones(9) / 9, mode='same')
        best = a[int(np.argmax(score))]
        v = 0.25 if ahead > 0.8 else 0.12
        return v, (v / 0.35) * 2.2 * best

    def _occ(self):
        p = 1.0 - 1.0 / (1.0 + np.exp(self.lo))
        occ = np.where(np.abs(self.lo) < 0.2, -1, (p * 100).astype(np.int16))
        return occ.astype(np.int8)

    def _integrate_scan(self, lx, ly, abs_angles, ranges, hits):
        step = self.res * 0.8
        n = int(ranges.max() / step) + 1
        s = np.arange(n) * step
        px = lx + np.cos(abs_angles)[:, None] * s[None, :]
        py = ly + np.sin(abs_angles)[:, None] * s[None, :]
        mask = s[None, :] < (ranges[:, None] - self.res)
        cx = ((px - self.ox) / self.res).astype(int)
        cy = ((py - self.oy) / self.res).astype(int)
        ok = mask & (cx >= 0) & (cx < self.W) & (cy >= 0) & (cy < self.H)
        np.add.at(self.lo, (cy[ok], cx[ok]), -0.12)
        ex = ((lx + np.cos(abs_angles) * ranges - self.ox) / self.res).astype(int)
        ey = ((ly + np.sin(abs_angles) * ranges - self.oy) / self.res).astype(int)
        ok2 = hits & (ex >= 0) & (ex < self.W) & (ey >= 0) & (ey < self.H)
        np.add.at(self.lo, (ey[ok2], ex[ok2]), 0.9)
        np.clip(self.lo, -4, 4, out=self.lo)

    def _camera(self, cam_x, cam_y):
        W, H, fov = 320, 200, math.radians(62)
        cols = self.yaw + np.linspace(fov / 2, -fov / 2, W)
        d, idx = raycast(cam_x, cam_y, cols, 12.0)
        d = d * np.cos(cols - self.yaw)
        img = np.zeros((H, W, 3), np.float32)
        yy = np.arange(H)[:, None]
        sky = np.linspace(40, 20, H // 2)[:, None, None] * np.array([0.8, 1.0, 1.4])
        floor = np.linspace(40, 110, H - H // 2)[:, None, None] * np.array([1.0, 1.0, 1.05])
        img[:H // 2] = sky
        img[H // 2:] = floor
        hgt = np.clip(0.35 / np.maximum(d, 0.05) * H * 0.9, 0, H * 3)
        top = (H / 2 - hgt * 0.62)[None, :]
        bot = (H / 2 + hgt * 0.38)[None, :]
        wall = (yy >= top) & (yy <= bot)
        shade = np.clip(1.3 - d / 6.0, 0.25, 1.0)[None, :, None]
        col = SEG_COL[idx][None, :, :] * shade
        img = np.where(wall[..., None], col, img)
        return np.clip(img, 0, 255).astype(np.uint8)

    def _loop(self):
        g = self.g
        L, T, R = g['wheelbase'], g['track'], g['wheel_radius']
        n_rays = 400
        rel = np.linspace(-math.pi, math.pi, n_rays, endpoint=False)
        dt, k = 0.04, 0
        while self.running:
            t0 = time.monotonic()
            lx = self.x + g['lidar_x'] * math.cos(self.yaw)
            ly = self.y + g['lidar_x'] * math.sin(self.yaw)
            ranges, _ = raycast(lx, ly, rel + self.yaw, 12.0)
            ranges = ranges + np.random.normal(0, 0.005, n_rays)
            if self.state.estop:
                v_cmd, w_cmd = 0.0, 0.0
            elif time.monotonic() - self.cmd_t < 0.5:
                v_cmd, w_cmd = self.cmd
            else:
                v_cmd, w_cmd = self._autopilot(ranges, rel)
            d_cmd, _, _ = K.twist_to_ackermann(v_cmd, w_cmd, L, T, g['max_steer'])
            self.v += K.clamp(v_cmd - self.v, -0.8 * dt, 0.8 * dt)
            self.delta += K.clamp(d_cmd - self.delta, -3 * dt, 3 * dt)
            w = self.v * math.tan(self.delta) / L
            nx, ny, nyaw = K.integrate_pose(self.x, self.y, self.yaw, self.v, w, dt)
            if raycast(self.x, self.y, np.array([math.atan2(ny - self.y, nx - self.x)]),
                       1.0)[0][0] > 0.14 or abs(self.v) < 1e-3:
                self.x, self.y, self.yaw = nx, ny, nyaw
            else:
                self.v = 0.0                                   # bumped – stop, then recover
                self.bumped = True
            kk = T * math.tan(self.delta) / (2 * L)
            vl, vr = self.v * (1 - kk), self.v * (1 + kk)
            fl, fr = K.front_wheel_angles(self.delta, L, T)
            fvl, fvr = K.front_wheel_speeds(self.v, self.delta, L, T)
            for i, vv in enumerate((vl, vr, fvl, fvr)):
                self.pos[i] += vv / R * dt
            s = self.state
            s.update('odom', dict(x=self.x, y=self.y, yaw=self.yaw, v=self.v, w=w))
            s.set_pose(self.x, self.y, self.yaw, 'map')
            s.update('wheels', dict(steer=self.delta, fl_steer=fl, fr_steer=fr, rl=self.pos[0],
                                    rr=self.pos[1], fl=self.pos[2], fr=self.pos[3],
                                    rl_vel=vl / R, rr_vel=vr / R), rate='joint_states')
            s.update('debug', dict(v_target=v_cmd, duty_l=vl / g['max_speed'],
                                   duty_r=vr / g['max_speed']))
            tt = time.monotonic()
            s.update('imu', dict(roll=1.2 * math.sin(tt * 1.7) + random.gauss(0, .1),
                                 pitch=0.8 * math.sin(tt * 1.1) + random.gauss(0, .1),
                                 yaw=math.degrees(self.yaw), gz=w + random.gauss(0, 0.01),
                                 ax=0.0, ay=self.v * w, az=9.81))
            if k % 3 == 0:     # ~8 Hz scan + mapping
                scan_ang = list((rel - g['lidar_yaw'] + math.pi) % (2 * math.pi) - math.pi)
                s.update('scan', dict(angles=scan_ang, ranges=list(ranges), frame='laser_link'))
                self._integrate_scan(lx, ly, rel + self.yaw, ranges, ranges < 11.9)
            if k % 25 == 0:    # 1 Hz map like SLAM Toolbox
                s.update('map', dict(w=self.W, h=self.H, res=self.res, ox=self.ox, oy=self.oy,
                                     data=self._occ().tobytes()))
            if k % 3 == 1:
                img = self._camera(self.x + 0.125 * math.cos(self.yaw),
                                   self.y + 0.125 * math.sin(self.yaw))
                s.update('camera', dict(kind='rgb8', w=img.shape[1], h=img.shape[0],
                                        step=img.shape[1] * 3, data=img.tobytes()))
            if k % 25 == 0:
                self.battery -= 0.0008
                s.update('battery', dict(v=self.battery, pct=(self.battery / 3 - 3.3) / 0.9))
            if k % 3 == 2:
                s.push_history()
            k += 1
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
