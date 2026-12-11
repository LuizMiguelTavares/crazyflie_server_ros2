"""Crazyflie server. Arguments override config/server.yaml only when given, e.g.

    ros2 launch crazyflie_server server.launch.py ids:=[7] use_high_level:=true manual_z_velocity:=true
    ros2 launch crazyflie_server server.launch.py ids:=[9] time_sync:=true
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDES = ('ids', 'use_high_level', 'manual_z_velocity', 'use_body_rate',
             'time_sync', 'time_sync_imu_filtered')


def server(context):
    config = Path(get_package_share_directory('crazyflie_server'), 'config', 'server.yaml')
    overrides = {name: yaml.safe_load(value) for name in OVERRIDES
                 if (value := LaunchConfiguration(name).perform(context))}
    return [Node(package='crazyflie_server', executable='server', name='crazyflie_server',
                 output='screen', parameters=[str(config), overrides])]


def generate_launch_description():
    arguments = [DeclareLaunchArgument(name, default_value='') for name in OVERRIDES]
    return LaunchDescription(arguments + [OpaqueFunction(function=server)])
