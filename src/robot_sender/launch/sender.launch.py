import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('robot_sender'),
        'config',
        'sender_params.yaml'
    )

    return LaunchDescription([
        Node(
            package='robot_sender',
            executable='sender_node',
            name='sender_node',
            parameters=[params_file],
            output='screen'
        )
    ])
