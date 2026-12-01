"""Laptop demo – NO hardware, NO Gazebo.
The base driver runs in MOCK mode (simulated motors) so RViz shows the steering linkage and
spinning wheels, the dashboard animates, and you can drive with the web joystick or teleop.

  ros2 launch ackermann_bot display.launch.py                 # demo figure-8 driving
  ros2 launch ackermann_bot display.launch.py demo:=false     # drive yourself (dashboard / keyboard)
  ros2 launch ackermann_bot display.launch.py gui:=true       # manual joint sliders instead
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from common import SHARE, geometry, robot_description, drive_params  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument  # noqa: E402
from launch.conditions import IfCondition, UnlessCondition  # noqa: E402
from launch.substitutions import LaunchConfiguration as LC  # noqa: E402
from launch_ros.actions import Node  # noqa: E402


def generate_launch_description():
    g = geometry()
    gui = LC('gui')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='joint_state_publisher_gui sliders instead of mock drive'),
        DeclareLaunchArgument('demo', default_value='true', description='auto-drive figure-8'),
        DeclareLaunchArgument('pattern', default_value='figure8',
                              description='figure8 | slalom | square | reverse_park'),
        DeclareLaunchArgument('rviz', default_value='true'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description(sim=False)}]),

        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(gui)),

        Node(package='ackermann_bot', executable='base_driver', output='screen',
             condition=UnlessCondition(gui),
             parameters=[drive_params(g), {'mode': 'mock'}]),

        Node(package='ackermann_bot', executable='demo_drive', output='screen',
             condition=IfCondition(LC('demo')),
             parameters=[{'pattern': LC('pattern'), 'speed': 0.25}]),

        Node(package='ackermann_bot', executable='dashboard', output='screen',
             parameters=[drive_params(g), {'robot_mode': 'mock',
                                           'lidar_yaw': float(g['lidar_yaw']),
                                           'lidar_x': float(g['lidar_x'])}]),

        Node(package='rviz2', executable='rviz2', condition=IfCondition(LC('rviz')),
             arguments=['-d', os.path.join(SHARE, 'rviz', 'ackermann.rviz')]),
    ])
