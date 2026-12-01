"""REAL ROBOT – run on the Raspberry Pi 5.

  ros2 launch ackermann_bot robot.launch.py
  ros2 launch ackermann_bot robot.launch.py camera:=false ekf:=false imu_protocol:=mpu6050

Then on your laptop (same Wi-Fi, same ROS_DOMAIN_ID):
  ros2 launch ackermann_bot monitor.launch.py        # RViz with the live robot
  browser → http://<pi-ip>:8080                      # live dashboard + joystick
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from common import SHARE, geometry, robot_description, drive_params  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, OpaqueFunction  # noqa: E402
from launch.conditions import IfCondition  # noqa: E402
from launch.substitutions import LaunchConfiguration as LC  # noqa: E402
from launch_ros.actions import Node  # noqa: E402


def nodes(context):
    g = geometry()
    use_ekf = LC('ekf').perform(context).lower() == 'true'
    out = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description(sim=False)}]),

        Node(package='ackermann_bot', executable='base_driver', output='screen',
             parameters=[drive_params(g), os.path.join(SHARE, 'config', 'base_driver.yaml'),
                         {'mode': 'real', 'publish_tf': not use_ekf}]),

        Node(package='ackermann_bot', executable='wit_imu', output='screen',
             parameters=[{'protocol': LC('imu_protocol'), 'port': LC('imu_port'),
                          'baud': int(LC('imu_baud').perform(context))}]),

        Node(package='sllidar_ros2', executable='sllidar_node', output='screen',
             parameters=[{'channel_type': 'serial', 'serial_port': LC('lidar_port'),
                          'serial_baudrate': 460800, 'frame_id': 'laser_link',
                          'inverted': False, 'angle_compensate': True,
                          'scan_mode': 'Standard'}]),

        Node(package='camera_ros', executable='camera_node', output='screen',
             condition=IfCondition(LC('camera')),
             namespace='camera', name='camera',
             parameters=[{'width': 640, 'height': 480, 'format': 'RGB888',
                          'frame_id': 'camera_optical_link'}],
             remappings=[('~/image_raw', '/camera/image_raw'),
                         ('~/image_raw/compressed', '/camera/image_raw/compressed'),
                         ('~/camera_info', '/camera/camera_info')]),

        Node(package='ackermann_bot', executable='dashboard', output='screen',
             parameters=[drive_params(g), {'robot_mode': 'real',
                                           'lidar_yaw': float(g['lidar_yaw']),
                                           'lidar_x': float(g['lidar_x'])}]),
    ]
    if use_ekf:
        out.append(Node(package='robot_localization', executable='ekf_node',
                        name='ekf_filter_node', output='screen',
                        parameters=[os.path.join(SHARE, 'config', 'ekf.yaml')]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ekf', default_value='true',
                              description='fuse wheel odom + IMU with robot_localization'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),
        DeclareLaunchArgument('imu_protocol', default_value='wit', description='wit | mpu6050'),
        DeclareLaunchArgument('imu_port', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('imu_baud', default_value='9600'),
        OpaqueFunction(function=nodes),
    ])
