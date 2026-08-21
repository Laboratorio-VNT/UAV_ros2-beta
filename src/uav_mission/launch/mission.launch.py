import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('uav_mission'), 'config', 'mission.yaml')

    config_arg = DeclareLaunchArgument(
        'config', default_value=default_config,
        description='YAML con los waypoints y los parámetros de evasión')

    return LaunchDescription([
        config_arg,
        Node(
            package='uav_mission',
            executable='mission_node',
            name='mission_node',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
    ])
