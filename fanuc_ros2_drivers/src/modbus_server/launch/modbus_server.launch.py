from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='modbus_server',
            executable='modbus_server_node',
            name='modbus_server_node',
            output='screen',
            parameters=[{
                'host': '0.0.0.0',
                'port': 1502,
                'log_interval': 10.0,
            }],
        )
    ])
