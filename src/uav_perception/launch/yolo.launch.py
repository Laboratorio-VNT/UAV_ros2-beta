import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('uav_perception'), 'config', 'yolo.yaml')

    config_arg = DeclareLaunchArgument(
        'config', default_value=default_config,
        description='YAML con el modelo y los umbrales de YOLO')

    return LaunchDescription([
        config_arg,
        Node(
            package='uav_perception',
            executable='yolo_detector',
            name='yolo_detector',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
    ])
