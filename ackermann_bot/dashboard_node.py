#!/usr/bin/env python3
"""Live web dashboard: open http://<pi-ip>:8080 on any phone/laptop on the same network.

Subscribes: /odom /joint_states /imu /scan /battery_state /base/debug /cmd_vel
            /camera/image_raw/compressed (preferred) or /camera/image_raw
Publishes : /cmd_vel from the on-screen joystick (only while a finger/mouse is on it)
"""
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, LaserScan, BatteryState, Image, CompressedImage
from std_msgs.msg import Float32MultiArray

from ackermann_bot import kinematics as K
from ackermann_bot.dashboard_server import SharedState, start_server, system_stats


class RateMeter:
    def __init__(self):
        self.stamps = []

    def tick(self):
        now = time.monotonic()
        self.stamps.append(now)
        while self.stamps and now - self.stamps[0] > 2.0:
            self.stamps.pop(0)

    def hz(self):
        now = time.monotonic()
        s = [t for t in self.stamps if now - t <= 2.0]
        return round(len(s) / 2.0, 1)


class Dashboard(Node):
    def __init__(self):
        super().__init__('dashboard')
        p = self.declare_parameter
        p('port', 8080)
        p('rate_hz', 15.0)
        p('enable_teleop', True)
        p('teleop_timeout', 0.4)
        p('scan_points', 240)
        p('camera_fps', 10.0)
        p('camera_width', 480)
        p('robot_mode', 'real')
        for k, v in (('wheel_radius', 0.0325), ('wheelbase', 0.17), ('track', 0.165),
                     ('max_steer', 0.45), ('max_speed', 0.35), ('lidar_yaw', math.pi),
                     ('lidar_x', 0.04)):
            p(k, v)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        cfg = {k: g(k) for k in ('wheel_radius', 'wheelbase', 'track', 'max_steer', 'max_speed',
                                 'lidar_yaw', 'lidar_x')}
        cfg['mode'] = g('robot_mode')
        self.state = SharedState(cfg)
        self.scan_points = g('scan_points')
        self.cam_period = 1.0 / g('camera_fps')
        self.cam_width = g('camera_width')
        self.teleop_timeout = g('teleop_timeout')
        self.L, self.T = g('wheelbase'), g('track')
        self.rates = {k: RateMeter() for k in
                      ('odom', 'joint_states', 'imu', 'scan', 'camera', 'battery', 'cmd_vel')}
        self.last_cam = 0.0
        self.scan_seq = 0
        self.got_compressed = False
        self.teleop_active = False

        sd = qos_profile_sensor_data
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(JointState, 'joint_states', self.on_js, sd)
        self.create_subscription(Imu, 'imu', self.on_imu, sd)
        self.create_subscription(LaserScan, 'scan', self.on_scan, sd)
        self.create_subscription(BatteryState, 'battery_state', self.on_bat, 10)
        self.create_subscription(Float32MultiArray, 'base/debug', self.on_dbg, 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(CompressedImage, 'camera/image_raw/compressed', self.on_jpeg, sd)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, sd)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.encoder = self._make_jpeg_encoder()
        try:
            web_dir = os.path.join(get_package_share_directory('ackermann_bot'), 'web')
        except Exception:
            web_dir = os.path.join(os.path.dirname(__file__), 'web')
        self.server = start_server(self.state, web_dir, port=g('port'), rate_hz=g('rate_hz'),
                                   teleop=g('enable_teleop'))
        self.create_timer(0.05, self.teleop_tick)
        self.create_timer(1.0, self.slow_tick)
        self.get_logger().info(f'Dashboard → http://<this-machine-ip>:{g("port")}')

    # ─────────────────────────── subscriptions ───────────────────────────
    def on_odom(self, m: Odometry):
        self.rates['odom'].tick()
        q = m.pose.pose.orientation
        _, _, yaw = K.quaternion_to_euler(q.x, q.y, q.z, q.w)
        self.state.update(odom={'x': m.pose.pose.position.x, 'y': m.pose.pose.position.y,
                                'yaw': yaw, 'v': m.twist.twist.linear.x,
                                'w': m.twist.twist.angular.z})

    def on_js(self, m: JointState):
        self.rates['joint_states'].tick()
        d = dict(zip(m.name, m.position))
        vel = dict(zip(m.name, m.velocity)) if m.velocity else {}
        fl = d.get('front_left_steer_joint', 0.0)
        fr = d.get('front_right_steer_joint', 0.0)
        # virtual (bicycle) angle from the two wheel angles
        cot = 0.0
        if abs(fl) > 1e-4 and abs(fr) > 1e-4:
            cot = 0.5 * (1 / math.tan(fl) + 1 / math.tan(fr))
        delta = math.atan(1 / cot) if abs(cot) > 1e-6 else 0.0
        self.state.update(wheels={
            'steer': delta, 'fl_steer': fl, 'fr_steer': fr,
            'rl': d.get('rear_left_wheel_joint', 0.0), 'rr': d.get('rear_right_wheel_joint', 0.0),
            'fl': d.get('front_left_wheel_joint', 0.0), 'fr': d.get('front_right_wheel_joint', 0.0),
            'rl_vel': vel.get('rear_left_wheel_joint', 0.0),
            'rr_vel': vel.get('rear_right_wheel_joint', 0.0)})

    def on_imu(self, m: Imu):
        self.rates['imu'].tick()
        q = m.orientation
        r, p, y = K.quaternion_to_euler(q.x, q.y, q.z, q.w)
        self.state.update(imu={'roll': math.degrees(r), 'pitch': math.degrees(p),
                               'yaw': math.degrees(y), 'gz': m.angular_velocity.z,
                               'ax': m.linear_acceleration.x, 'ay': m.linear_acceleration.y,
                               'az': m.linear_acceleration.z})

    def on_scan(self, m: LaserScan):
        self.rates['scan'].tick()
        n = len(m.ranges)
        if n == 0:
            return
        step = max(1, n // self.scan_points)
        pts = []
        for i in range(0, n, step):
            r = m.ranges[i]
            pts.append(round(r, 3) if m.range_min < r < m.range_max and math.isfinite(r) else 0)
        valid = [r for r in pts if r > 0]
        self.scan_seq += 1
        self.state.update(scan={'seq': self.scan_seq, 'amin': m.angle_min,
                                'ainc': m.angle_increment * step,
                                'r': pts, 'rmax': m.range_max,
                                'closest': min(valid) if valid else None})

    def on_bat(self, m: BatteryState):
        self.rates['battery'].tick()
        self.state.update(battery={'v': m.voltage, 'i': m.current, 'pct': m.percentage})

    def on_dbg(self, m: Float32MultiArray):
        d = list(m.data) + [0.0] * 7
        self.state.update(debug={'v_target': d[0], 'v_meas': d[1], 'steer': d[2],
                                 'duty_l': d[3], 'duty_r': d[4], 'vl': d[5], 'vr': d[6]})

    def on_cmd(self, m: Twist):
        self.rates['cmd_vel'].tick()
        self.state.update(cmd={'v': m.linear.x, 'w': m.angular.z})

    # ─────────────────────────── camera ───────────────────────────
    def _make_jpeg_encoder(self):
        try:
            import cv2
            import numpy as np

            def enc(img):
                arr = np.frombuffer(img.data, np.uint8).reshape(img.height, img.step)
                if img.encoding in ('rgb8', 'bgr8'):
                    arr = arr[:, :img.width * 3].reshape(img.height, img.width, 3)
                    if img.encoding == 'rgb8':
                        arr = arr[:, :, ::-1]
                elif img.encoding in ('mono8',):
                    arr = arr[:, :img.width]
                else:
                    return None
                if arr.shape[1] > self.cam_width:
                    h = int(arr.shape[0] * self.cam_width / arr.shape[1])
                    arr = cv2.resize(arr, (self.cam_width, h))
                ok, buf = cv2.imencode('.jpg', arr, [cv2.IMWRITE_JPEG_QUALITY, 70])
                return buf.tobytes() if ok else None
            return enc
        except ImportError:
            self.get_logger().warn('OpenCV not found – raw images not streamed '
                                   '(compressed topic still works)')
            return None

    def on_jpeg(self, m: CompressedImage):
        self.got_compressed = True
        now = time.monotonic()
        if now - self.last_cam < self.cam_period:
            return
        if 'jpeg' in m.format or 'jpg' in m.format:
            self.last_cam = now
            self.rates['camera'].tick()
            self.state.set_jpeg(bytes(m.data))

    def on_image(self, m: Image):
        if self.got_compressed or self.encoder is None:
            return
        now = time.monotonic()
        if now - self.last_cam < self.cam_period:
            return
        self.last_cam = now
        jpg = self.encoder(m)
        if jpg:
            self.rates['camera'].tick()
            self.state.set_jpeg(jpg)

    # ─────────────────────────── teleop / periodic ───────────────────────────
    def teleop_tick(self):
        st = self.state
        fresh = time.monotonic() - st.cmd_time < self.teleop_timeout
        if st.estop:
            self.cmd_pub.publish(Twist())          # keep forcing zero while E-STOP is latched
            self.teleop_active = False
            return
        if fresh:
            t = Twist()
            t.linear.x, t.angular.z = st.cmd
            self.cmd_pub.publish(t)
            self.teleop_active = True
        elif self.teleop_active:
            self.cmd_pub.publish(Twist())          # release → one stop command
            self.teleop_active = False

    def slow_tick(self):
        self.state.update(rates={k: r.hz() for k, r in self.rates.items()},
                          sys=system_stats(), teleop_active=self.teleop_active)


def main():
    rclpy.init()
    node = Dashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
