from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='camera_server',
            executable='camera_server_node',
            name='camera_server_node',
            output='screen',
            parameters=[{
                'modbus_host':     'localhost',
                'modbus_port':     1502,
                'poll_interval':   0.1,
                'camera_index':    0,
                'capture_timeout': 5.0,
            }],
        )
    ])
