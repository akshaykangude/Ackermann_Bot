#!/usr/bin/env python3
"""Autonomous demo choreography on /cmd_vel – figure-eight, slalom, reverse park.
Use it to see the steering + wheel animation in RViz/Gazebo/dashboard without a joystick.

  ros2 run ackermann_bot demo_drive --ros-args -p pattern:=figure8 -p speed:=0.25
  pattern: figure8 | slalom | square | reverse_park
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class DemoDrive(Node):
    def __init__(self):
        super().__init__('demo_drive')
        self.declare_parameter('pattern', 'figure8')
        self.declare_parameter('speed', 0.25)
        self.declare_parameter('turn_radius', 0.6)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.t0 = self.get_clock().now()
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'demo pattern: {self.get_parameter("pattern").value}  (Ctrl-C stops)')

    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        v = self.get_parameter('speed').value
        r = self.get_parameter('turn_radius').value
        pattern = self.get_parameter('pattern').value
        w = 0.0
        if pattern == 'figure8':
            loop_t = 2 * math.pi * r / v                 # time for one full circle
            w = (v / r) * (1 if (t % (2 * loop_t)) < loop_t else -1)
        elif pattern == 'slalom':
            w = (v / r) * math.sin(2 * math.pi * t / 4.0)
        elif pattern == 'square':
            leg, turn = 3.0, (math.pi / 2) * r / v
            phase = t % (leg + turn)
            w = 0.0 if phase < leg else v / r
        elif pattern == 'reverse_park':
            phase = t % 12.0
            if phase < 4:
                w = 0.0
            elif phase < 7:
                v, w = -v * 0.6, -(v * 0.6) / r
            elif phase < 9:
                v, w = -v * 0.6, (v * 0.6) / r
            else:
                v, w = 0.0, 0.0
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = DemoDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
