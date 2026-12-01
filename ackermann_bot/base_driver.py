#!/usr/bin/env python3
"""Ackermann base driver for the Hiwonder metal chassis on a Raspberry Pi 5.

  /cmd_vel (Twist) ─► Ackermann kinematics ─► steering servo (LD-1501MG)
                                          └─► electronic differential ─► 2× PI ─► motor driver
  rear encoders ─► wheel speeds ─► /odom, odom→base_footprint TF, /joint_states (animated wheels)

mode:=real  → drives the GPIO hardware
mode:=mock  → no hardware; a first-order motor model is simulated so RViz + the dashboard
              animate exactly as on the real robot (great for testing on your laptop).
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, BatteryState
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster

from ackermann_bot import kinematics as K


class BaseDriver(Node):
    def __init__(self):
        super().__init__('base_driver')
        p = self.declare_parameter
        p('mode', 'mock')                 # 'real' | 'mock'
        # motor backend: 'i2c_hiwonder' = Hiwonder 4-ch I²C encoder driver (default)
        #                'gpio'         = direct GPIO motor driver (MDD3A) + GPIO encoders
        p('motor_backend', 'i2c_hiwonder')
        p('i2c_bus', 1)
        p('i2c_address', 0x34)
        p('left_channel', 3)              # Hiwonder sample wiring: M3 = left, M1 = right
        p('right_channel', 1)
        p('i2c_control', 'speed')         # 'speed' (board PID) | 'pwm' (this node's PI)
        p('motor_type', 3)                # 3 = JGB37-520
        p('encoder_polarity', 0)
        p('driver_battery', True)         # publish /battery_state from the board's ADC
        # geometry (overridden from config/geometry.yaml by the launch files)
        p('wheel_radius', 0.0325)
        p('wheelbase', 0.170)
        p('track', 0.165)
        p('max_steer', 0.45)
        p('max_speed', 0.35)
        # control
        p('rate_hz', 50.0)
        p('cmd_timeout', 0.5)
        p('max_accel', 0.8)               # m/s² ramp
        p('max_steer_rate', 3.0)          # rad/s ramp
        p('kp', 0.8)
        p('ki', 4.0)
        p('kd', 0.0)
        p('kff', 1.0)
        p('min_duty', 0.08)               # overcomes gearbox stiction
        # motor driver pins (BCM numbering)
        p('gpiochip', -1)
        p('driver_type', 'ab')            # 'ab' (Cytron MDD3A) | 'pwm_dir' (Cytron MDD10A)
        p('pwm_freq', 1000)
        p('left_pin1', 17)
        p('left_pin2', 27)
        p('right_pin1', 22)
        p('right_pin2', 23)
        p('left_motor_invert', False)
        p('right_motor_invert', True)     # motors are mirrored on the chassis
        # encoders
        p('left_enc_a', 24)
        p('left_enc_b', 25)
        p('right_enc_a', 6)
        p('right_enc_b', 16)
        p('left_enc_invert', False)
        p('right_enc_invert', True)
        p('encoder_cpr', 3960.0)          # 11 PPR × 4 (x4 decoding) × 90:1 gearbox, per WHEEL rev
        # steering servo
        p('servo_backend', 'hw_pwm')      # 'hw_pwm' (GPIO12 PWM0) | 'lgpio'
        p('servo_pin', 12)
        p('servo_pwm_chip', -1)
        p('servo_pwm_channel', 0)
        p('servo_center_us', 1500.0)
        p('servo_us_per_rad', 637.0)      # 2000 µs / π for a 1:1 linkage – calibrate!
        p('servo_invert', False)
        p('servo_min_us', 900.0)
        p('servo_max_us', 2100.0)
        # outputs
        p('publish_tf', True)             # set False when robot_localization EKF owns odom→base
        p('odom_frame', 'odom')
        p('base_frame', 'base_footprint')
        p('battery_monitor', False)       # INA219 on I2C-1
        p('ina219_address', 0x40)
        p('battery_cells', 3)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.mode = g('mode')
        self.R, self.L, self.T = g('wheel_radius'), g('wheelbase'), g('track')
        self.max_steer, self.max_speed = g('max_steer'), g('max_speed')
        self.dt_nominal = 1.0 / g('rate_hz')
        self.cmd_timeout = g('cmd_timeout')
        self.max_accel, self.max_steer_rate = g('max_accel'), g('max_steer_rate')
        self.min_duty = g('min_duty')
        self.cpr = g('encoder_cpr')
        self.publish_tf = g('publish_tf')
        self.odom_frame, self.base_frame = g('odom_frame'), g('base_frame')
        self.servo_cfg = dict(center_us=g('servo_center_us'), us_per_rad=g('servo_us_per_rad'),
                              invert=g('servo_invert'), min_us=g('servo_min_us'),
                              max_us=g('servo_max_us'))

        self.pid_l = K.PI(g('kp'), g('ki'), g('kd'), g('kff'))
        self.pid_r = K.PI(g('kp'), g('ki'), g('kd'), g('kff'))

        # state
        self.cmd_v = self.cmd_w = 0.0
        self.last_cmd = 0.0
        self.v_ref = 0.0                       # ramped speed command
        self.delta = 0.0                       # current (ramped) steering angle
        self.x = self.y = self.yaw = 0.0
        self.pos = {'rl': 0.0, 'rr': 0.0, 'fl': 0.0, 'fr': 0.0}   # wheel spin angles
        self.meas_l = self.meas_r = 0.0        # m/s
        self.duty_l = self.duty_r = 0.0
        self.mock_vl = self.mock_vr = 0.0
        self.prev_counts = None
        self.prev_t = time.monotonic()

        self.hw = None
        if self.mode == 'real' and g('motor_backend') == 'i2c_hiwonder':
            self._init_i2c_hardware(g)
        elif self.mode == 'real':
            self._init_hardware(g)
        else:
            self.get_logger().info('MOCK mode – no GPIO, simulated motors (RViz/dashboard demo)')

        self.battery = None
        self.cells = g('battery_cells')
        if self.hw and 'drv' in self.hw and g('driver_battery'):
            self.battery = self.hw['drv']          # Hiwonder board measures its supply voltage
        elif g('battery_monitor'):
            try:
                from ackermann_bot.hardware import INA219
                self.battery = INA219(address=g('ina219_address'))
                self.cells = g('battery_cells')
            except Exception as e:
                self.get_logger().warn(f'INA219 not available: {e}')

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.js_pub = self.create_publisher(JointState, 'joint_states', qos_profile_sensor_data)
        self.dbg_pub = self.create_publisher(Float32MultiArray, 'base/debug', 10)
        self.bat_pub = self.create_publisher(BatteryState, 'battery_state', 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_timer(self.dt_nominal, self.loop)
        if self.battery:
            self.create_timer(1.0, self.publish_battery)
        self.get_logger().info(
            f'base_driver up: mode={self.mode} R={self.R} L={self.L} T={self.T} '
            f'cpr={self.cpr} max_speed={self.max_speed}')

    # ─────────────────────────── hardware ───────────────────────────
    def _init_hardware(self, g):
        from ackermann_bot import hardware as H
        h = H.open_rp1_chip(g('gpiochip'))
        self.hw = {'h': h}
        self.hw['ml'] = H.MotorChannel(h, g('left_pin1'), g('left_pin2'), g('driver_type'),
                                       g('pwm_freq'), g('left_motor_invert'))
        self.hw['mr'] = H.MotorChannel(h, g('right_pin1'), g('right_pin2'), g('driver_type'),
                                       g('pwm_freq'), g('right_motor_invert'))
        self.hw['el'] = H.QuadratureEncoder(h, g('left_enc_a'), g('left_enc_b'),
                                            g('left_enc_invert'))
        self.hw['er'] = H.QuadratureEncoder(h, g('right_enc_a'), g('right_enc_b'),
                                            g('right_enc_invert'))
        try:
            if g('servo_backend') == 'hw_pwm':
                self.hw['servo'] = H.HardwarePWMServo(g('servo_pwm_chip'), g('servo_pwm_channel'))
                self.get_logger().info(f'servo: hardware PWM {self.hw["servo"].base}')
            else:
                raise RuntimeError('lgpio requested')
        except Exception as e:
            self.get_logger().warn(f'hardware PWM unavailable ({e}) → lgpio servo on '
                                   f'GPIO{g("servo_pin")}')
            self.hw['servo'] = H.LgpioServo(h, g('servo_pin'))
        self.hw['servo'].set_pulse_us(self.servo_cfg['center_us'])
        self.get_logger().info('REAL mode – GPIO hardware initialised')

    def _init_i2c_hardware(self, g):
        from ackermann_bot import hardware as H
        drv = H.HiwonderI2CMotorDriver(g('i2c_bus'), g('i2c_address'), g('motor_type'),
                                       g('encoder_polarity'))
        # pulses per 10 ms at max_speed  (wheel rev/s × counts/rev / 100)
        p10 = self.max_speed / (2 * math.pi * self.R) * self.cpr / 100.0
        ctl = g('i2c_control')
        self.hw = {'drv': drv, 'closed_loop': ctl == 'speed'}
        self.hw['ml'] = H.HiwonderChannelMotor(drv, g('left_channel'), ctl,
                                               g('left_motor_invert'), p10)
        self.hw['mr'] = H.HiwonderChannelMotor(drv, g('right_channel'), ctl,
                                               g('right_motor_invert'), p10)
        self.hw['el'] = H.HiwonderChannelEncoder(drv, g('left_channel'), g('left_enc_invert'))
        self.hw['er'] = H.HiwonderChannelEncoder(drv, g('right_channel'), g('right_enc_invert'))
        try:
            if g('servo_backend') != 'hw_pwm':
                raise RuntimeError('lgpio requested')
            self.hw['servo'] = H.HardwarePWMServo(g('servo_pwm_chip'), g('servo_pwm_channel'))
        except Exception as e:
            self.get_logger().warn(f'hardware PWM unavailable ({e}) → lgpio servo')
            self.hw['h'] = H.open_rp1_chip(g('gpiochip'))
            self.hw['servo'] = H.LgpioServo(self.hw['h'], g('servo_pin'))
        self.hw['servo'].set_pulse_us(self.servo_cfg['center_us'])
        v = drv.voltage()
        self.get_logger().info(f'REAL mode – Hiwonder I²C driver @0x{g("i2c_address"):02x}, '
                               f'left=M{g("left_channel")} right=M{g("right_channel")}, '
                               f'control={ctl}, {p10:.0f} pulses/10ms at max, battery {v:.2f} V')

    def _apply(self, duty_l, duty_r, delta):
        if self.hw:
            self.hw['ml'].set(duty_l)
            self.hw['mr'].set(duty_r)
            self.hw['servo'].set_pulse_us(K.steer_to_pulse_us(delta, **self.servo_cfg))

    # ─────────────────────────── callbacks ───────────────────────────
    def on_cmd(self, msg: Twist):
        self.cmd_v = K.clamp(msg.linear.x, -self.max_speed, self.max_speed)
        self.cmd_w = msg.angular.z
        self.last_cmd = time.monotonic()

    def loop(self):
        now = time.monotonic()
        dt = max(1e-3, now - self.prev_t)
        self.prev_t = now

        # 1) command with timeout + ramps
        v_cmd, w_cmd = (self.cmd_v, self.cmd_w)
        if now - self.last_cmd > self.cmd_timeout:
            v_cmd, w_cmd = 0.0, 0.0
        delta_cmd, _, _ = K.twist_to_ackermann(v_cmd, w_cmd, self.L, self.T, self.max_steer)
        self.v_ref += K.clamp(v_cmd - self.v_ref, -self.max_accel * dt, self.max_accel * dt)
        self.delta += K.clamp(delta_cmd - self.delta, -self.max_steer_rate * dt,
                              self.max_steer_rate * dt)
        k = self.T * math.tan(self.delta) / (2.0 * self.L)
        tgt_l, tgt_r = self.v_ref * (1 - k), self.v_ref * (1 + k)

        # 2) measure wheel speeds
        if self.hw:
            cl, cr = self.hw['el'].read(), self.hw['er'].read()
            if self.prev_counts is None:
                self.prev_counts = (cl, cr)
            dl = (cl - self.prev_counts[0]) / self.cpr * 2 * math.pi
            dr = (cr - self.prev_counts[1]) / self.cpr * 2 * math.pi
            self.prev_counts = (cl, cr)
            # light low-pass on velocity, positions integrate exactly
            a = 0.5
            self.meas_l = a * self.meas_l + (1 - a) * dl * self.R / dt
            self.meas_r = a * self.meas_r + (1 - a) * dr * self.R / dt
            self.pos['rl'] += dl
            self.pos['rr'] += dr
        else:
            tau = 0.15   # simulated motor time constant
            self.mock_vl += (tgt_l - self.mock_vl) * min(1.0, dt / tau)
            self.mock_vr += (tgt_r - self.mock_vr) * min(1.0, dt / tau)
            self.meas_l, self.meas_r = self.mock_vl, self.mock_vr
            self.pos['rl'] += self.meas_l / self.R * dt
            self.pos['rr'] += self.meas_r / self.R * dt

        # 3) closed-loop control
        if self.hw and self.hw.get('closed_loop'):
            # Hiwonder board runs its own speed PID → send the speed fraction directly
            self.duty_l, self.duty_r = tgt_l / self.max_speed, tgt_r / self.max_speed
        elif abs(tgt_l) < 1e-3 and abs(tgt_r) < 1e-3 and abs(v_cmd) < 1e-3:
            self.pid_l.reset()
            self.pid_r.reset()
            self.duty_l = self.duty_r = 0.0
        else:
            s = self.max_speed
            self.duty_l = self._deadband(self.pid_l.update(tgt_l / s, self.meas_l / s, dt))
            self.duty_r = self._deadband(self.pid_r.update(tgt_r / s, self.meas_r / s, dt))
        self._apply(self.duty_l, self.duty_r, self.delta)

        # 4) odometry
        v, w = K.rear_to_body(self.meas_l, self.meas_r, self.delta, self.L, self.T)
        self.x, self.y, self.yaw = K.integrate_pose(self.x, self.y, self.yaw, v, w, dt)
        fl_v, fr_v = K.front_wheel_speeds(v, self.delta, self.L, self.T)
        self.pos['fl'] += fl_v / self.R * dt
        self.pos['fr'] += fr_v / self.R * dt
        self.publish(v, w, fl_v, fr_v)

    def _deadband(self, d):
        if abs(d) < 1e-3:
            return 0.0
        return math.copysign(self.min_duty + (1 - self.min_duty) * abs(d), d)

    # ─────────────────────────── publishing ───────────────────────────
    def publish(self, v, w, fl_v, fr_v):
        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = K.yaw_to_quaternion(self.yaw)

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x, od.pose.pose.position.y = self.x, self.y
        od.pose.pose.orientation.x, od.pose.pose.orientation.y = qx, qy
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        od.twist.twist.linear.x, od.twist.twist.angular.z = v, w
        pc = [0.0] * 36
        pc[0] = pc[7] = 0.01
        pc[14] = pc[21] = pc[28] = 1e6
        pc[35] = 0.05
        od.pose.covariance = pc
        tc = [0.0] * 36
        tc[0] = 0.002
        tc[7] = 1e-4             # non-holonomic: vy ≈ 0, fuse it with confidence
        tc[14] = tc[21] = tc[28] = 1e6
        tc[35] = 0.02
        od.twist.covariance = tc
        self.odom_pub.publish(od)

        if self.tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x, t.transform.translation.y = self.x, self.y
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tf.sendTransform(t)

        left, right = K.front_wheel_angles(self.delta, self.L, self.T)
        js = JointState()
        js.header.stamp = stamp
        js.name = ['rear_left_wheel_joint', 'rear_right_wheel_joint',
                   'front_left_steer_joint', 'front_right_steer_joint',
                   'front_left_wheel_joint', 'front_right_wheel_joint']
        js.position = [self.pos['rl'], self.pos['rr'], left, right, self.pos['fl'], self.pos['fr']]
        js.velocity = [self.meas_l / self.R, self.meas_r / self.R, 0.0, 0.0,
                       fl_v / self.R, fr_v / self.R]
        self.js_pub.publish(js)

        dbg = Float32MultiArray()
        # [target_v, measured_v, steer_rad, duty_l, duty_r, v_left, v_right]
        dbg.data = [float(self.v_ref), float(v), float(self.delta), float(self.duty_l),
                    float(self.duty_r), float(self.meas_l), float(self.meas_r)]
        self.dbg_pub.publish(dbg)

    def publish_battery(self):
        try:
            volts, amps = self.battery.voltage(), self.battery.current()
        except Exception as e:
            self.get_logger().warn(f'INA219 read failed: {e}', throttle_duration_sec=10)
            return
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.voltage, b.current = float(volts), float(-amps)
        per_cell = volts / max(1, self.cells)
        b.percentage = float(K.clamp((per_cell - 3.3) / (4.2 - 3.3), 0.0, 1.0))
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        b.present = True
        self.bat_pub.publish(b)
        if per_cell < 3.4:
            self.get_logger().warn(f'LOW BATTERY {volts:.2f} V', throttle_duration_sec=30)

    def shutdown(self):
        if self.hw:
            for k in ('ml', 'mr'):
                self.hw[k].stop()
            for k in ('el', 'er'):
                self.hw[k].close()
            self.hw['servo'].set_pulse_us(self.servo_cfg['center_us'])
            time.sleep(0.2)
            self.hw['servo'].close()
            try:
                import lgpio
                lgpio.gpiochip_close(self.hw['h'])
            except Exception:
                pass


def main():
    rclpy.init()
    node = BaseDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
