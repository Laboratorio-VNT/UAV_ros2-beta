import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    urdf_path = os.path.join(
        get_package_share_directory('bridge_foxglove'),
        'urdf',
        'x500.urdf'
    )
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    return LaunchDescription([

        # Ancla fija: map y odom coinciden en el origen (0,0,0, sin rotación).
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
            name='map_to_odom_broadcaster',
            output='screen'
        ),

        # Traduce odometría de PX4 (NED) a TF de ROS2 (ENU): odom -> base_link
        Node(
            package='bridge_foxglove',
            executable='odom_tf_broadcaster',
            name='odom_tf_broadcaster',
            output='screen'
        ),

        # Bridge de GPS
        Node(
            package='bridge_foxglove',
            executable='gps_bridge',
            name='gps_bridge',
            output='screen'
        ),

        # Bridge de velocidad
        Node(
            package='bridge_foxglove',
            executable='speed_bridge',
            name='speed_bridge',
            output='screen'
        ),

        # Puente WebSocket para Foxglove Studio
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen'
        ),

        # Publica el URDF en /robot_description para que Foxglove dibuje el modelo 3D
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}]
        ),
    ])
