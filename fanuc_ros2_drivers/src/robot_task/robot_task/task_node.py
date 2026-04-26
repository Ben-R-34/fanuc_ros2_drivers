"""
Entry point — selects Robot1TaskNode or Robot2TaskNode based on robot_index arg.

Usage:
    ros2 run robot_task task_node --ros-args -p robot_index:=1
    ros2 run robot_task task_node --ros-args -p robot_index:=2

Or via launch file (recommended):
    ros2 launch robot_task task.launch.py robot_index:=1
"""

import asyncio
import sys
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor

from robot_task.robot1_node import Robot1TaskNode
from robot_task.robot2_node import Robot2TaskNode


def _peek_robot_index() -> int:
    """
    Resolve robot_index before node creation.  Checked in priority order:

    1. Inline ROS2 param: --ros-args -p robot_index:=N  (from launch cli_overrides)
    2. YAML params file:  --params-file <file>           (from launch config_file)
    3. Default: 1
    """
    # Priority 1: inline ROS2 arg (robot_index:=N appears in sys.argv)
    for arg in sys.argv:
        if arg.startswith('robot_index:='):
            try:
                return int(arg.split(':=', 1)[1])
            except ValueError:
                pass

    # Priority 2: YAML params file — search the node-specific section first,
    # then any section that contains robot_index.
    for i, arg in enumerate(sys.argv):
        if arg == '--params-file' and i + 1 < len(sys.argv):
            try:
                import yaml
                with open(sys.argv[i + 1]) as f:
                    params = yaml.safe_load(f) or {}
                # Check node-name-keyed sections (robot1_task_node / robot2_task_node)
                for name in ('robot1_task_node', 'robot2_task_node', 'robot_task_node'):
                    section = params.get(name, {})
                    if isinstance(section, dict):
                        idx = section.get('ros__parameters', {}).get('robot_index')
                        if idx is not None:
                            return int(idx)
                # Fallback: any section with robot_index
                for node_params in params.values():
                    if isinstance(node_params, dict):
                        idx = node_params.get('ros__parameters', {}).get('robot_index')
                        if idx is not None:
                            return int(idx)
            except Exception:
                pass

    return 1


def main(args=None):
    rclpy.init(args=args)

    robot_index = _peek_robot_index()
    node = Robot1TaskNode() if robot_index == 1 else Robot2TaskNode()

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        asyncio.run(node.execute_task())
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted")
    finally:
        node._shutdown_event.set()
        node._modbus.disconnect()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
