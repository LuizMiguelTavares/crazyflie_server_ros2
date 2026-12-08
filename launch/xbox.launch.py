"""Xbox controller for one Crazyflie, e.g.

    ros2 launch crazyflie_server xbox.launch.py id:=7
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution([FindPackageShare('crazyflie_server'), 'config', 'xbox.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('id', default_value='7'),
        DeclareLaunchArgument('device_id', default_value='0'),
        DeclareLaunchArgument('config', default_value=default_config),
        # The deadzone is applied once, by the xbox node.
        Node(package='joy', executable='joy_node', name='crazyflie_joy', output='screen',
             parameters=[{'device_id': LaunchConfiguration('device_id'), 'deadzone': 0.0}]),
        Node(package='crazyflie_server', executable='xbox', name='xbox', output='screen',
             namespace=['cf', LaunchConfiguration('id')],
             parameters=[LaunchConfiguration('config')]),
    ])
