"""Shared helpers for the launch files (not a launch file itself)."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue

PKG = 'ackermann_bot'
SHARE = get_package_share_directory(PKG)
GEOMETRY_FILE = os.path.join(SHARE, 'config', 'geometry.yaml')


def geometry():
    with open(GEOMETRY_FILE) as f:
        return yaml.safe_load(f)


def robot_description(sim=False):
    xacro_file = os.path.join(SHARE, 'urdf', 'ackermann_bot.urdf.xacro')
    return ParameterValue(
        Command(['xacro ', xacro_file, ' sim:=', 'true' if sim else 'false',
                 ' geometry_file:=', GEOMETRY_FILE]),
        value_type=str)


def drive_params(g):
    """Subset of geometry passed to the drive / dashboard nodes."""
    keys = ('wheel_radius', 'wheelbase', 'track', 'max_steer', 'max_speed')
    return {k: float(g[k]) for k in keys}
