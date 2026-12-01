"""Nav2 autonomous navigation for the Ackermann robot (needs SLAM Toolbox running for map→odom).

  ros2 launch ackermann_bot nav.launch.py                    # real robot (EKF odom)
  ros2 launch ackermann_bot nav.launch.py use_sim_time:=true # Gazebo
Send goals with RViz "2D Goal Pose" or right-click-drag on the map in the Control Center app.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from common import SHARE  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, OpaqueFunction  # noqa: E402
from launch.substitutions import LaunchConfiguration as LC  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

LIFECYCLE = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
             'velocity_smoother', 'bt_navigator']


def nodes(context):
    sim = LC('use_sim_time').perform(context).lower() == 'true'
    pfile = os.path.join(SHARE, 'config', 'nav2_params.yaml')
    # Gazebo has no EKF → plain /odom
    over = {'use_sim_time': sim}
    if sim:
        over['odom_topic'] = '/odom'
    common = dict(output='screen', parameters=[pfile, over])
    return [
        Node(package='nav2_controller', executable='controller_server',
             remappings=[('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_smoother', executable='smoother_server', **common),
        Node(package='nav2_planner', executable='planner_server', **common),
        Node(package='nav2_behaviors', executable='behavior_server',
             remappings=[('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')], **common),
        Node(package='nav2_bt_navigator', executable='bt_navigator', **common),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': sim, 'autostart': True, 'node_names': LIFECYCLE}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=nodes),
    ])
