"""Gazebo Harmonic simulation + RViz + live dashboard.

  ros2 launch ackermann_bot sim.launch.py                    # spawn in the test arena
  ros2 launch ackermann_bot sim.launch.py demo:=true         # + auto figure-8
  ros2 run teleop_twist_keyboard teleop_twist_keyboard       # or the dashboard joystick
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from common import SHARE, geometry, robot_description, drive_params  # noqa: E402

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction  # noqa: E402
from launch.conditions import IfCondition  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from launch.substitutions import LaunchConfiguration as LC  # noqa: E402
from launch_ros.actions import Node  # noqa: E402


def generate_launch_description():
    g = geometry()
    sim_time = {'use_sim_time': True}
    world = os.path.join(SHARE, 'worlds', 'track.sdf')
    gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('demo', default_value='false'),
        DeclareLaunchArgument('pattern', default_value='figure8'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('x', default_value='-2.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch),
                                 launch_arguments={'gz_args': f'-r {world}',
                                                   'on_exit_shutdown': 'true'}.items()),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description(sim=True)}, sim_time]),

        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'ackermann_bot',
                        '-x', LC('x'), '-y', LC('y'), '-z', '0.03', '-Y', LC('yaw')]),

        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(SHARE, 'config', 'gz_bridge.yaml')},
                         sim_time]),

        Node(package='ackermann_bot', executable='dashboard', output='screen',
             parameters=[drive_params(g), sim_time,
                         {'robot_mode': 'sim', 'lidar_yaw': float(g['lidar_yaw']),
                          'lidar_x': float(g['lidar_x'])}]),

        Node(package='rviz2', executable='rviz2', condition=IfCondition(LC('rviz')),
             arguments=['-d', os.path.join(SHARE, 'rviz', 'ackermann.rviz')],
             parameters=[sim_time]),

        TimerAction(period=6.0, actions=[
            Node(package='ackermann_bot', executable='demo_drive', output='screen',
                 condition=IfCondition(LC('demo')),
                 parameters=[{'pattern': LC('pattern'), 'speed': 0.25}, sim_time])]),
    ])
