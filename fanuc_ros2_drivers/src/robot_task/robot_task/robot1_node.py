"""
Robot 1 Task Node — pips 1 → 3 → 5
====================================
Sequence per cycle:
  Cycle 0 : pick from dice_pose → camera loop → conveyor drop → start belt forward
  Cycle 1 : own sensor trips → pick from conveyor → camera loop → conveyor drop → ...
  Cycle 2 : own sensor trips → pick from conveyor → camera loop → conveyor drop → done

After rotation (wrong pip):
  Cycle 0  : dice is still at dice_pose  → re-pick via OPEN_GRIPPER
  Cycles 1+ : dice is at conveyor_pickup → re-pick via OPEN_GRIPPER_CV
"""

from robot_task.base_node import RobotTaskBase
from robot_task.states import State


class Robot1TaskNode(RobotTaskBase):

    _PIP_SEQUENCE           = [1, 3, 5]
    _CONVEYOR_DIR           = 'forward'
    _FIRST_STATE_AFTER_HOME = State.OPEN_GRIPPER

    def __init__(self):
        super().__init__('robot1_task_node')

    def _post_rotate_pick_state(self) -> State:
        # Cycle 0: dice stayed at dice_pose — re-open and descend there.
        # Cycles 1+: dice stayed on conveyor — use conveyor pickup sequence.
        return State.OPEN_GRIPPER if self._cycle == 0 else State.OPEN_GRIPPER_CV

    async def execute_task(self):
        await self._run(self._base_handlers())
