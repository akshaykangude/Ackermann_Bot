"""Laptop side while the real robot runs: RViz only (robot_state_publisher runs on the Pi).
Make sure both machines use the same ROS_DOMAIN_ID and are on the same network."""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from common import SHARE  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument  # noqa: E402
from launch.substitutions import LaunchConfiguration, PythonExpression  # noqa: E402
from launch_ros.actions import Node  # noqa: E402


def generate_launch_description():
    # config:=mapping → fixed frame 'map', top-down view (use while SLAM runs)
    rviz_file = PythonExpression(["'", os.path.join(SHARE, 'rviz', ''), "' + '",
                                  LaunchConfiguration('config'), "' + '.rviz'"])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='ackermann', description='ackermann | mapping'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file]),
    ])
