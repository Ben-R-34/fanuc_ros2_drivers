"""
Launch file for a single robot's task node (dice → camera → conveyor).

For a two-robot setup, launch this file once per robot with different
robot_name, robot_ip, and robot_index arguments.  The modbus_server is
launched separately (once, shared by both robots):

    Terminal 1:  ros2 launch modbus_server modbus_server.launch.py
    Terminal 2:  ros2 launch robot_task task.launch.py robot_ip:=<IP1> robot_index:=1
    Terminal 3:  ros2 launch robot_task task.launch.py robot_ip:=<IP2> robot_index:=2

ROBOT_NAME and ROBOT_IP are resolved in priority order:
  1. Command-line argument (robot_name:= / robot_ip:=)
  2. Environment variable ROBOT_NAME / ROBOT_IP
  3. robot_name defaults to 'bunsen'; robot_ip raises if unset.

Additional node parameters can be overridden on the command line, e.g.:
    robot_ip:=<IP> robot_index:=2 desired_pip:=4 max_retries:=6
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution


# ---------------------------------------------------------------------------
# Resolve robot_name, robot_ip, and any extra CLI parameter overrides
# ---------------------------------------------------------------------------

robot_name = os.environ.get('ROBOT_NAME', 'bunsen')
robot_ip   = os.environ.get('ROBOT_IP', '')

cli_overrides = {}

for arg in sys.argv:
    if arg.startswith('robot_name:='):
        robot_name = arg.split(':=', 1)[1]
    elif arg.startswith('robot_ip:='):
        robot_ip = arg.split(':=', 1)[1]
    elif ':=' in arg:
        key, val = arg.split(':=', 1)
        try:
            cli_overrides[key] = int(val)
        except ValueError:
            try:
                cli_overrides[key] = float(val)
            except ValueError:
                cli_overrides[key] = val

cli_overrides['robot_name'] = robot_name


# ---------------------------------------------------------------------------
# Launch description
# ---------------------------------------------------------------------------

def generate_launch_description():
    if not robot_ip:
        raise RuntimeError(
            "ROBOT_IP not set. Pass it on the command line: robot_ip:=<IP>"
        )

    config_file = os.path.join(
        get_package_share_directory('robot_task'),
        'config',
        'task_config.yaml',
    )

    # ── Robot driver nodes ────────────────────────────────────────────
    action_servers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('action_servers'), 'launch', 'action_servers.launch.py'
            ])
        ]),
        launch_arguments={'robot_name': robot_name, 'robot_ip': robot_ip}.items(),
    )

    message_publishers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('msg_publishers'), 'launch', 'message_publishers.launch.py'
            ])
        ]),
        launch_arguments={'robot_name': robot_name, 'robot_ip': robot_ip}.items(),
    )

    srv_services = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('srv_services'), 'launch', 'srv_services.launch.py'
            ])
        ]),
        launch_arguments={'robot_name': robot_name, 'robot_ip': robot_ip}.items(),
    )

    # ── Task node ─────────────────────────────────────────────────────
    task_node = Node(
        package='robot_task',
        executable='task_node',
        name='robot_task_node',
        output='screen',
        parameters=[config_file, cli_overrides],
    )

    return LaunchDescription([
        action_servers,
        message_publishers,
        srv_services,
        task_node,
    ])
