"""
Robot 2 Task Node — pips 2 → 4 → 6
====================================
Sequence per cycle:
  Cycles 0-1 : own sensor trips → pick from conveyor → camera loop
                 → conveyor drop → start belt reverse → wait other sensor
  Cycle 2    : own sensor trips → pick from conveyor → camera loop
                 → place at final_home_pose → done

Rotation setdown
----------------
R2 always sets the dice down at dice_pose (a fixed stable surface next to the
robot) rather than back on the conveyor belt.  After rotation it re-picks from
that same dice_pose before heading to the camera again.

Calibrate dice_x/y/z in task_config.yaml (R2 section) to a stable flat surface
within R2's reach that is separate from the conveyor.

Gripper
-------
R2 uses the Schunk gripper (command: 'open' / 'close') rather than the OnRobot
gripper (width / force).  _create_action_clients replaces _gripper_client with
a SchunkGripper ActionClient, and _send_gripper maps width → open/close command.
"""

import asyncio
import time

from rclpy.action import ActionClient

from fanuc_interfaces.action import SchunkGripper

from robot_task.base_node import RobotTaskBase
from robot_task.states import State
from modbus_server.register_map import ROBOT_STATE_TO_CONVEYOR


class Robot2TaskNode(RobotTaskBase):

    _PIP_SEQUENCE           = [2, 4, 6]
    _CONVEYOR_DIR           = 'reverse'
    _FIRST_STATE_AFTER_HOME = State.WAIT_OWN_SENSOR

    def __init__(self):
        super().__init__('robot2_task_node')

    # ── Schunk gripper ────────────────────────────────────────────────

    def _create_action_clients(self):
        super()._create_action_clients()
        robot_ns = self.get_parameter('robot_name').value
        # Replace the OnRobot gripper client with the Schunk gripper client.
        self._gripper_client = ActionClient(
            self, SchunkGripper, f'/{robot_ns}/schunk_gripper'
        )

    async def _send_gripper(self, width, force):
        command = 'open' if width >= self.gripper_open_width else 'close'
        self.get_logger().info(f"  SchunkGripper  command={command}")
        goal = SchunkGripper.Goal()
        goal.command = command
        goal_handle = await self._await_future(
            self._gripper_client.send_goal_async(goal)
        )
        if not goal_handle.accepted:
            raise RuntimeError(f"SchunkGripper goal '{command}' rejected")
        result = await self._await_future(goal_handle.get_result_async())
        if not result.result.success:
            raise RuntimeError(f"SchunkGripper '{command}' failed")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, time.sleep, self.gripper_settle_time)

    # ── Rotation setdown / re-pick routing ───────────────────────────

    @property
    def _setdown_pose(self) -> dict:
        """R2 always sets down at its dedicated dice surface, not the conveyor."""
        return self.dice_pose

    def _next_state_after_pip_found(self) -> State:
        if self._cycle == len(self._PIP_SEQUENCE) - 1:
            return State.SAFE_HOME_TO_FINAL
        return State.SAFE_HOME_TO_CV_DROP

    def _post_rotate_pick_state(self) -> State:
        # After rotation the dice is at dice_pose — always re-pick from there.
        return State.OPEN_GRIPPER

    # ── Final home placement (cycle 2 only) ───────────────────────────

    async def _handle_safe_home_to_final(self):
        self.get_logger().info("[SAFE_HOME_TO_FINAL]")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_TO_CONVEYOR)
        await self._send_joint_pose(self.home_joints)
        return State.APPROACH_FINAL_HOME

    async def _handle_approach_final_home(self):
        self.get_logger().info("[APPROACH_FINAL_HOME]")
        await self._send_cart_pose(**self._approach(self.final_home_pose))
        return State.DESCEND_FINAL_HOME

    async def _handle_descend_final_home(self):
        self.get_logger().info("[DESCEND_FINAL_HOME]")
        await self._send_cart_pose(**self.final_home_pose)
        return State.RELEASE_FINAL

    async def _handle_release_final(self):
        self.get_logger().info("[RELEASE_FINAL] placing dice at final home position")
        await self._send_gripper(self.gripper_open_width, force=30)
        return State.ASCEND_FINAL_HOME

    async def _handle_ascend_final_home(self):
        self.get_logger().info("[ASCEND_FINAL_HOME]")
        await self._send_cart_pose(**self._approach(self.final_home_pose))
        return State.FINAL_HOME

    async def execute_task(self):
        handlers = {
            **self._base_handlers(),
            State.SAFE_HOME_TO_FINAL:  self._handle_safe_home_to_final,
            State.APPROACH_FINAL_HOME: self._handle_approach_final_home,
            State.DESCEND_FINAL_HOME:  self._handle_descend_final_home,
            State.RELEASE_FINAL:       self._handle_release_final,
            State.ASCEND_FINAL_HOME:   self._handle_ascend_final_home,
        }
        await self._run(handlers)
