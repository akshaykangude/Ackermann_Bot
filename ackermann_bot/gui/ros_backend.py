"""Live ROS 2 data source for the Control Center."""
import math
import os
import subprocess
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, \
    qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import Imu, JointState, LaserScan, BatteryState, Image, CompressedImage
from std_msgs.msg import Float32MultiArray

from ackermann_bot import kinematics as K
from ackermann_bot.gui.model import RobotState


class _GuiNode(Node):
    def __init__(self, state: RobotState, log):
        super().__init__('control_center')
        self.s, self.log = state, log
        self.last_filtered = 0.0
        sd = qos_profile_sensor_data
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Odometry, '/odom', lambda m: self.on_odom(m, False), 10)
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: self.on_odom(m, True), 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, sd)
        self.create_subscription(Imu, '/imu', self.on_imu, sd)
        self.create_subscription(LaserScan, '/scan', self.on_scan, sd)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(BatteryState, '/battery_state', self.on_bat, 10)
        self.create_subscription(Float32MultiArray, '/base/debug', self.on_dbg, 10)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_subscription(CompressedImage, '/camera/image_raw/compressed', self.on_jpeg, sd)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, sd)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        from tf2_ros import Buffer, TransformListener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.create_timer(0.05, self.lookup_pose)
        self.create_timer(0.1, self.s.push_history)
        self.got_jpeg = False
        self.last_cam = 0.0
        self.echo_sub = None
        self.echo_text = ''
        self.echo_rate = None

    # ── TF: robot pose in map (SLAM running) or odom ──
    def lookup_pose(self):
        from rclpy.time import Time
        for frame in ('map', 'odom'):
            try:
                t = self.tf_buffer.lookup_transform(frame, 'base_footprint', Time())
                q = t.transform.rotation
                _, _, yaw = K.quaternion_to_euler(q.x, q.y, q.z, q.w)
                self.s.set_pose(t.transform.translation.x, t.transform.translation.y, yaw, frame)
                return
            except Exception:
                continue

    def on_odom(self, m, filtered):
        now = time.monotonic()
        if filtered:
            self.last_filtered = now
        elif now - self.last_filtered < 1.0:
            return                       # EKF output is available → prefer it
        q = m.pose.pose.orientation
        _, _, yaw = K.quaternion_to_euler(q.x, q.y, q.z, q.w)
        self.s.update('odom', dict(x=m.pose.pose.position.x, y=m.pose.pose.position.y, yaw=yaw,
                                   v=m.twist.twist.linear.x, w=m.twist.twist.angular.z))

    def on_js(self, m):
        d = dict(zip(m.name, m.position))
        vel = dict(zip(m.name, m.velocity)) if len(m.velocity) == len(m.name) else {}
        fl, fr = d.get('front_left_steer_joint', 0.0), d.get('front_right_steer_joint', 0.0)
        cot = 0.5 * (1 / math.tan(fl) + 1 / math.tan(fr)) if abs(fl) > 1e-4 and abs(fr) > 1e-4 else 0
        steer = math.atan(1 / cot) if abs(cot) > 1e-6 else 0.0
        self.s.update('wheels', dict(
            steer=steer, fl_steer=fl, fr_steer=fr,
            rl=d.get('rear_left_wheel_joint', 0.0), rr=d.get('rear_right_wheel_joint', 0.0),
            fl=d.get('front_left_wheel_joint', 0.0), fr=d.get('front_right_wheel_joint', 0.0),
            rl_vel=vel.get('rear_left_wheel_joint', 0.0), rr_vel=vel.get('rear_right_wheel_joint', 0.0)),
            rate='joint_states')

    def on_imu(self, m):
        q = m.orientation
        r, p, y = K.quaternion_to_euler(q.x, q.y, q.z, q.w)
        self.s.update('imu', dict(roll=math.degrees(r), pitch=math.degrees(p), yaw=math.degrees(y),
                                  gz=m.angular_velocity.z, ax=m.linear_acceleration.x,
                                  ay=m.linear_acceleration.y, az=m.linear_acceleration.z))

    def on_scan(self, m):
        n = len(m.ranges)
        step = max(1, n // 720)
        ang, rng = [], []
        for i in range(0, n, step):
            r = m.ranges[i]
            if m.range_min < r < m.range_max and math.isfinite(r):
                ang.append(m.angle_min + i * m.angle_increment)
                rng.append(r)
        self.s.update('scan', dict(angles=ang, ranges=rng, frame=m.header.frame_id))

    def on_map(self, m):
        i = m.info
        self.s.update('map', dict(w=i.width, h=i.height, res=i.resolution,
                                  ox=i.origin.position.x, oy=i.origin.position.y,
                                  data=np.asarray(m.data, dtype=np.int8).tobytes()))
        self.log(f'map update {i.width}×{i.height} @ {i.resolution:.3f} m')

    def on_bat(self, m):
        self.s.update('battery', dict(v=m.voltage, pct=m.percentage))

    def on_dbg(self, m):
        d = list(m.data) + [0.0] * 7
        self.s.update('debug', dict(v_target=d[0], duty_l=d[3], duty_r=d[4]))

    def on_plan(self, m):
        self.s.update('plan', [(p.pose.position.x, p.pose.position.y) for p in m.poses])

    def on_jpeg(self, m):
        self.got_jpeg = True
        if time.monotonic() - self.last_cam < 0.06:
            return
        self.last_cam = time.monotonic()
        self.s.update('camera', dict(kind='jpeg', data=bytes(m.data)))

    def on_image(self, m):
        if self.got_jpeg or time.monotonic() - self.last_cam < 0.06:
            return
        if m.encoding not in ('rgb8', 'bgr8', 'mono8'):
            return
        self.last_cam = time.monotonic()
        self.s.update('camera', dict(kind=m.encoding, w=m.width, h=m.height, step=m.step,
                                     data=bytes(m.data)))

    # ── generic echo for the Topics tab ──
    def set_echo(self, topic, type_name):
        if self.echo_sub is not None:
            self.destroy_subscription(self.echo_sub)
            self.echo_sub = None
        self.echo_text = ''
        if not topic:
            return
        from rosidl_runtime_py.utilities import get_message
        from rosidl_runtime_py import message_to_yaml
        from ackermann_bot.gui.model import RateMeter
        cls = get_message(type_name)
        self.echo_rate = RateMeter()
        heavy = type_name in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/PointCloud2',
                              'nav_msgs/msg/OccupancyGrid', 'sensor_msgs/msg/CompressedImage')

        def cb(msg):
            self.echo_rate.tick()
            if heavy:
                h = getattr(msg, 'header', None)
                self.echo_text = f'[{type_name}] large message – header:\n' + (
                    message_to_yaml(h) if h is not None else '')
            else:
                txt = message_to_yaml(msg)
                self.echo_text = txt if len(txt) < 20000 else txt[:20000] + '\n…'
        self.echo_sub = self.create_subscription(cls, topic, cb, qos_profile_sensor_data)


class RosBackend:
    name = 'ROS 2'

    def __init__(self, log=print):
        self.state = RobotState()
        self.log = log
        rclpy.init()
        self.node = _GuiNode(self.state, log)
        self.exec = MultiThreadedExecutor(num_threads=3)
        self.exec.add_node(self.node)
        self.thread = threading.Thread(target=self.exec.spin, daemon=True)
        self._estop_timer = self.node.create_timer(0.05, self._estop_tick)

    def start(self):
        self.thread.start()
        self.log('ROS 2 backend started – listening for /odom /scan /map /imu /camera …')

    def stop(self):
        try:
            self.node.cmd_pub.publish(Twist())
            self.exec.shutdown()
            self.node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass

    def snapshot(self):
        return self.state.snapshot()

    # ── commands ──
    def send_cmd(self, v, w):
        if self.state.estop:
            return
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.node.cmd_pub.publish(t)
        self.state.update('cmd', (v, w))

    def set_estop(self, on):
        self.state.estop = bool(on)
        if on:
            self.node.cmd_pub.publish(Twist())
            self._cancel_nav()
        self.log('E-STOP ' + ('LATCHED' if on else 'released'))

    def _estop_tick(self):
        if self.state.estop:
            self.node.cmd_pub.publish(Twist())

    def _cancel_nav(self):
        """Cancel every Nav2 goal (empty goal-id + zero stamp = cancel all)."""
        try:
            from action_msgs.srv import CancelGoal
            if not hasattr(self, '_cancel_cli'):
                self._cancel_cli = self.node.create_client(
                    CancelGoal, '/navigate_to_pose/_action/cancel_goal')
            if self._cancel_cli.service_is_ready():
                self._cancel_cli.call_async(CancelGoal.Request())
                self.log('Nav2 goals cancelled')
        except Exception:
            pass

    def _pose_msg(self, cls, x, y, yaw, frame):
        m = cls()
        m.header.frame_id = frame
        m.header.stamp = self.node.get_clock().now().to_msg()
        p = m.pose.pose if cls is PoseWithCovarianceStamped else m.pose
        p.position.x, p.position.y = float(x), float(y)
        _, _, p.orientation.z, p.orientation.w = K.yaw_to_quaternion(yaw)
        return m

    def send_goal(self, x, y, yaw):
        frame = self.state.snapshot()['frame']
        self.node.goal_pub.publish(self._pose_msg(PoseStamped, x, y, yaw, frame))
        self.log(f'goal → ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°) in {frame}')

    def set_initial_pose(self, x, y, yaw):
        m = self._pose_msg(PoseWithCovarianceStamped, x, y, yaw, 'map')
        m.pose.covariance[0] = m.pose.covariance[7] = 0.1
        m.pose.covariance[35] = 0.1
        self.node.init_pub.publish(m)
        self.log(f'initial pose → ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)')

    def save_map(self, path):
        path = os.path.expanduser(path)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)

        def work():
            self.log(f'saving map → {path}.pgm/.yaml …')
            r = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', path,
                                '--ros-args', '-p', 'save_map_timeout:=10.0'],
                               capture_output=True, text=True)
            self.log((r.stdout + r.stderr).strip()[-600:] or 'map_saver finished')
            r = subprocess.run(['ros2', 'service', 'call', '/slam_toolbox/serialize_map',
                                'slam_toolbox/srv/SerializePoseGraph', f"{{filename: '{path}'}}"],
                               capture_output=True, text=True, timeout=30)
            ok = 'result=0' in r.stdout or 'result: 0' in r.stdout
            self.log(f'pose-graph {"saved → " + path + ".posegraph" if ok else "save FAILED"}'
                     f' (needed for localization mode)')
        threading.Thread(target=work, daemon=True).start()

    def clear_trail(self):
        self.state.clear_trail()

    # ── topics tab ──
    def topics(self):
        return sorted((n, ', '.join(t)) for n, t in self.node.get_topic_names_and_types())

    def set_echo(self, topic, type_name):
        self.node.set_echo(topic, type_name)

    def echo(self):
        hz = self.node.echo_rate.hz() if self.node.echo_rate else 0.0
        return hz, self.node.echo_text
