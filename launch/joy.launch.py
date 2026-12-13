"""Gamepad teleop – run on the Pi alongside robot.launch.py.

  ros2 launch ackermann_bot joy.launch.py
  ros2 launch ackermann_bot joy.launch.py device_id:=1   # if the pad is not js0

Hold LB to drive (left stick = speed, right stick = steering), LB+RB = turbo.
Publishes /cmd_vel only while LB is held, so the web dashboard / Control Center still work.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CFG = os.path.join(get_package_share_directory('ackermann_bot'), 'config', 'joy_teleop.yaml')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device_id', default_value='0'),
        Node(package='joy', executable='joy_node', name='joy_node', output='screen',
             parameters=[CFG, {'device_id': ParameterValue(LC('device_id'), value_type=int)}]),
        Node(package='teleop_twist_joy', executable='teleop_node',
             name='teleop_twist_joy_node', output='screen',
             parameters=[CFG], remappings=[('/cmd_vel', '/cmd_vel')]),
    ])
