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


def main(args=None):
    rclpy.init(args=args)

    robot_index = 1
    for arg in (args or sys.argv):
        if isinstance(arg, str) and 'robot_index:=' in arg:
            try:
                robot_index = int(arg.split(':=')[1])
            except ValueError:
                pass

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
