"""SLAM Toolbox – build a map, or localise in a saved one.

  # MAPPING (robot or sim must already be running)
  ros2 launch ackermann_bot slam.launch.py                       # real robot
  ros2 launch ackermann_bot slam.launch.py use_sim_time:=true    # Gazebo

  # save (or press "Save map" in the Control Center app)
  ros2 run nav2_map_server map_saver_cli -f ~/maps/my_room
  ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/maps/my_room'}"

  # LOCALIZATION in a saved pose-graph
  ros2 launch ackermann_bot slam.launch.py mode:=localization map:=$HOME/maps/my_room
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from common import SHARE  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, OpaqueFunction  # noqa: E402
from launch.substitutions import LaunchConfiguration as LC  # noqa: E402
from launch_ros.actions import Node  # noqa: E402


def nodes(context):
    mode = LC('mode').perform(context)
    sim = LC('use_sim_time').perform(context).lower() == 'true'
    params = [os.path.join(SHARE, 'config', 'slam_mapping.yaml'), {'use_sim_time': sim}]
    if mode == 'localization':
        map_file = os.path.expanduser(LC('map').perform(context))
        if map_file.endswith('.posegraph'):
            map_file = map_file[:-len('.posegraph')]
        params.append({'mode': 'localization', 'map_file_name': map_file,
                       'map_start_at_dock': True})
        exe = 'localization_slam_toolbox_node'
    else:
        exe = 'async_slam_toolbox_node'
    return [Node(package='slam_toolbox', executable=exe, name='slam_toolbox',
                 output='screen', parameters=params)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', description='mapping | localization'),
        DeclareLaunchArgument('map', default_value='~/maps/my_room',
                              description='pose-graph path WITHOUT extension (localization)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=nodes),
    ])
