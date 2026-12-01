#!/usr/bin/env python3
"""IMU driver → sensor_msgs/Imu on /imu (+ /imu/rpy for humans).

protocol:=wit      Hiwonder / WitMotion serial IMU (JY901 / WT901 family, packets 0x55 0x5X).
                   Wire it to the Pi UART (GPIO14/15 → /dev/ttyAMA0) or plug its USB-TTL into USB.
protocol:=mpu6050  Bare MPU6050/MPU9250-type I2C module on I2C-1 (GPIO2/3), address 0x68.
                   Orientation from a complementary filter (yaw drifts – no magnetometer).
"""
import math
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3Stamped

from ackermann_bot.kinematics import euler_to_quaternion

G = 9.80665


class ImuNode(Node):
    def __init__(self):
        super().__init__('imu_node')
        self.declare_parameter('protocol', 'wit')
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baud', 9600)          # WitMotion factory default; Hiwonder often 115200
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x68)
        self.declare_parameter('rate_hz', 100.0)      # mpu6050 polling rate
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('use_magnetometer_yaw', False)   # indoors, mag yaw is unreliable
        self.declare_parameter('gyro_bias_samples', 200)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.frame_id = g('frame_id')
        self.use_mag_yaw = g('use_magnetometer_yaw')
        self.pub = self.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self.rpy_pub = self.create_publisher(Vector3Stamped, 'imu/rpy', 10)

        self.acc = [0.0, 0.0, G]
        self.gyr = [0.0, 0.0, 0.0]
        self.rpy = [0.0, 0.0, 0.0]
        self.quat = None
        self.yaw_int = 0.0
        self.last_t = None
        self._stop = False

        proto = g('protocol')
        if proto == 'wit':
            import serial
            self.ser = serial.Serial(g('port'), g('baud'), timeout=0.05)
            self.get_logger().info(f'WIT IMU on {g("port")} @ {g("baud")}')
            threading.Thread(target=self._wit_reader, daemon=True).start()
        elif proto == 'mpu6050':
            from smbus2 import SMBus
            self.bus, self.addr = SMBus(g('i2c_bus')), g('i2c_address')
            self.bus.write_byte_data(self.addr, 0x6B, 0x00)   # wake
            self.bus.write_byte_data(self.addr, 0x1A, 0x03)   # DLPF 44 Hz
            self.bus.write_byte_data(self.addr, 0x1B, 0x08)   # ±500 °/s
            self.bus.write_byte_data(self.addr, 0x1C, 0x00)   # ±2 g
            self.bias = self._calibrate(g('gyro_bias_samples'))
            self.create_timer(1.0 / g('rate_hz'), self._mpu_poll)
            self.get_logger().info(f'MPU6050 on i2c-{g("i2c_bus")} 0x{self.addr:02x}')
        else:
            raise ValueError(f'unknown protocol {proto}')

    # ─────────────────────────── WitMotion serial ───────────────────────────
    def _wit_reader(self):
        buf = bytearray()
        while not self._stop and rclpy.ok():
            try:
                buf += self.ser.read(64)
            except Exception as e:
                self.get_logger().error(f'serial error: {e}', throttle_duration_sec=5)
                time.sleep(0.5)
                continue
            while len(buf) >= 11:
                if buf[0] != 0x55:
                    del buf[0]
                    continue
                pkt = bytes(buf[:11])
                if (sum(pkt[:10]) & 0xFF) != pkt[10]:
                    del buf[0]
                    continue
                del buf[:11]
                self._wit_packet(pkt[1], struct.unpack('<hhhh', pkt[2:10]))

    def _wit_packet(self, kind, d):
        if kind == 0x51:                                   # acceleration (±16 g)
            self.acc = [v / 32768.0 * 16.0 * G for v in d[:3]]
        elif kind == 0x52:                                 # angular velocity (±2000 °/s)
            self.gyr = [math.radians(v / 32768.0 * 2000.0) for v in d[:3]]
        elif kind == 0x53:                                 # Euler angles (±180°)
            r, p, y = [math.radians(v / 32768.0 * 180.0) for v in d[:3]]
            self.rpy = [r, p, y if self.use_mag_yaw else self._integrated_yaw()]
            self.quat = None
            self._publish()                                # angle packet closes each frame
        elif kind == 0x59:                                 # quaternion (w, x, y, z)
            w, x, y, z = [v / 32768.0 for v in d]
            if self.use_mag_yaw:
                self.quat = (x, y, z, w)

    def _integrated_yaw(self):
        """Gyro-integrated yaw (relative, drift-limited by the EKF) – avoids magnetic disturbance
        from the motors."""
        now = time.monotonic()
        if self.last_t is not None:
            self.yaw_int += self.gyr[2] * (now - self.last_t)
            self.yaw_int = math.atan2(math.sin(self.yaw_int), math.cos(self.yaw_int))
        self.last_t = now
        return self.yaw_int

    # ─────────────────────────── MPU6050 I2C ───────────────────────────
    def _read_raw(self):
        b = self.bus.read_i2c_block_data(self.addr, 0x3B, 14)
        v = struct.unpack('>hhhhhhh', bytes(b))
        acc = [x / 16384.0 * G for x in v[0:3]]
        gyr = [math.radians(x / 65.5) for x in v[4:7]]
        return acc, gyr

    def _calibrate(self, n):
        self.get_logger().info('MPU6050: keep the robot still – calibrating gyro bias…')
        s = [0.0, 0.0, 0.0]
        for _ in range(n):
            _, gyr = self._read_raw()
            s = [a + b for a, b in zip(s, gyr)]
            time.sleep(0.005)
        return [a / n for a in s]

    def _mpu_poll(self):
        try:
            acc, gyr = self._read_raw()
        except OSError as e:
            self.get_logger().warn(f'I2C read failed: {e}', throttle_duration_sec=5)
            return
        gyr = [a - b for a, b in zip(gyr, self.bias)]
        now = time.monotonic()
        dt = 0.01 if self.last_t is None else now - self.last_t
        self.last_t = now
        ax, ay, az = acc
        roll_acc = math.atan2(ay, az)
        pitch_acc = math.atan2(-ax, math.hypot(ay, az))
        a = 0.98
        r = a * (self.rpy[0] + gyr[0] * dt) + (1 - a) * roll_acc
        p = a * (self.rpy[1] + gyr[1] * dt) + (1 - a) * pitch_acc
        y = math.atan2(math.sin(self.rpy[2] + gyr[2] * dt), math.cos(self.rpy[2] + gyr[2] * dt))
        self.acc, self.gyr, self.rpy = acc, gyr, [r, p, y]
        self._publish()

    # ─────────────────────────── output ───────────────────────────
    def _publish(self):
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame_id
        qx, qy, qz, qw = self.quat or euler_to_quaternion(*self.rpy)
        m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = qx, qy, qz, qw
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = self.gyr
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = self.acc
        m.orientation_covariance = [0.002, 0.0, 0.0, 0.0, 0.002, 0.0, 0.0, 0.0, 0.05]
        m.angular_velocity_covariance = [4e-4, 0.0, 0.0, 0.0, 4e-4, 0.0, 0.0, 0.0, 4e-4]
        m.linear_acceleration_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
        self.pub.publish(m)
        e = Vector3Stamped()
        e.header = m.header
        e.vector.x, e.vector.y, e.vector.z = [math.degrees(v) for v in self.rpy]
        self.rpy_pub.publish(e)


def main():
    rclpy.init()
    node = ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop = True
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
