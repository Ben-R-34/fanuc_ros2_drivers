"""
Robot 1 Task Node — pips 1 → 3 → 5
====================================
R1 starts with the dice and always drops on the ODD conveyor (drop_conveyor_ns).
It picks up from the EVEN conveyor (pickup_conveyor_ns) between cycles.

Full sequence:
  [cycle 0] HOME → pick dice → camera loop (find pip 1) → drop on odd conveyor
            → start odd → HOME → wait even sensor → stop even → pick up
  [cycle 1] camera loop (find pip 3) → drop on odd → start odd
            → HOME → wait even sensor → stop even → pick up
  [cycle 2] camera loop (find pip 5) → drop on odd → start odd → FINAL_HOME

After rotation (wrong pip):
  cycle 0  → dice is at dice_pose   → re-pick via OPEN_GRIPPER
  cycles 1+ → dice is on pickup conveyor → re-pick via OPEN_GRIPPER_CV

Config (task_config.yaml, robot_index=1):
  drop_conveyor_ns:   <odd conveyor robot_name>
  pickup_conveyor_ns: <even conveyor robot_name>
  prox_sensor_side:   <whichever side detects the even conveyor>
"""

from robot_task.base_node import RobotTaskBase
from robot_task.states import State

# ── Rotation step data (mirrors rotations.py — no robot-connection imports) ───
# All sequences end with 'place', leaving the die at the rest position and the
# gripper empty.  _execute_named_rotation translates steps to action-server calls.

_TRAVEL_Z = 60.0   # mm above any place/pick Z when approaching/departing

_ROLL_FORWARD = [
    ('move',  [669.417, -260.224,  -26.122,  156.453,  89.329,  65.890]),
    ('place', [669.417, -260.224, -142.992,  156.453,  89.329,  65.890]),
    ('move',  [669.417, -260.224,  -26.122,  156.453,  89.329,  65.890]),
    ('move',  [703.334, -365.535,   43.832, -177.805,  -1.434,  87.403]),
    ('pick',  [703.334, -365.535,  -60.608, -177.805,  -1.434,  87.403]),
    ('move',  [703.334, -365.535,   33.000, -177.805,  -1.434,  87.403]),
    ('move',  [669.417, -260.224,  -26.122,  156.453,  89.329,  65.890]),
    ('place', [669.417, -260.224, -142.992,  156.453,  89.329,  65.890]),
]

_SPIN_CCW = [
    ('pick',  [667.497, -348.564,  -77.243, -177.384,  -1.816,  89.122]),
    ('move',  [659.287, -359.247,   54.268,  178.150,   2.760, -177.932]),
    ('place', [667.497, -348.564,  -77.243, -179.744,   -.037, -171.821]),
    ('move',  [659.287, -359.247,   54.268, -177.384,  -1.816,  89.122]),
    ('pick',  [667.497, -348.564,  -77.243, -177.384,  -1.816,  89.122]),
    ('place', [667.497, -348.564,  -77.243, -177.384,  -1.816,  89.122]),
]

_SPIN_CW = [
    ('pick',  [667.497, -348.564,  -77.243, -177.384,  -1.816,  89.122]),
    ('move',  [659.287, -359.247,   54.268, -178.054,   2.526,   2.029]),
    ('place', [667.497, -348.564,  -77.243, -179.744,   -.037,   3.775]),
    ('move',  [659.287, -359.247,   54.268, -178.054,   2.526,   2.029]),
    ('pick',  [667.497, -348.564,  -77.243, -177.384,  -1.816,  89.122]),
    ('place', [667.497, -348.564,  -77.243, -177.384,  -1.816,  89.122]),
]

_ROLL_BACKWARD = _SPIN_CCW + _SPIN_CCW + _ROLL_FORWARD
_ROLL_RIGHT    = _SPIN_CCW + _ROLL_FORWARD
_ROLL_LEFT     = _SPIN_CW  + _ROLL_FORWARD

_ROTATIONS = {
    'roll_forward':  _ROLL_FORWARD,
    'roll_backward': _ROLL_BACKWARD,
    'roll_right':    _ROLL_RIGHT,
    'roll_left':     _ROLL_LEFT,
    'spin_cw':       _SPIN_CW,
    'spin_ccw':      _SPIN_CCW,
}


class Robot1TaskNode(RobotTaskBase):

    _PIP_SEQUENCE           = [1, 3, 5]
    _FIRST_STATE_AFTER_HOME = State.OPEN_GRIPPER

    def __init__(self):
        super().__init__('robot1_task_node')

    def _post_rotate_pick_state(self) -> State:
        # Cycle 0: dice stayed at dice_pose — re-open and descend there.
        # Cycles 1+: dice stayed on pickup conveyor — use conveyor pickup sequence.
        return State.OPEN_GRIPPER if self._cycle == 0 else State.OPEN_GRIPPER_CV

    async def _execute_named_rotation(self, rotation_name: str):
        """
        Translate an abstract rotation name to sequential action-server calls.

        Each step in the sequence is one of:
          ('move',  [x,y,z,w,p,r]) — move while holding the die
          ('place', [x,y,z,w,p,r]) — approach, lower, open gripper, lift clear
          ('pick',  [x,y,z,w,p,r]) — approach, lower, close gripper, lift up

        All sequences end with 'place', so the die is always left at the rest
        position and the gripper is empty when this method returns.
        """
        steps = _ROTATIONS.get(rotation_name)
        if steps is None:
            self.get_logger().error(f"[EXECUTE_ROTATION] unknown rotation '{rotation_name}'")
            return

        self.get_logger().info(f"[EXECUTE_ROTATION] '{rotation_name}' ({len(steps)} steps)")

        for step in steps:
            kind = step[0]

            if kind == 'move':
                x, y, z, w, p, r = step[1]
                await self._send_cart_pose(x, y, z, w, p, r)

            elif kind == 'place':
                x, y, z, w, p, r = step[1]
                await self._send_cart_pose(x, y, z + _TRAVEL_Z, w, p, r)
                await self._send_cart_pose(x, y, z, w, p, r)
                await self._send_gripper(self.gripper_open_width, force=30)
                await self._send_cart_pose(x, y, z + _TRAVEL_Z, w, p, r)

            elif kind == 'pick':
                x, y, z, w, p, r = step[1]
                await self._send_cart_pose(x, y, z + _TRAVEL_Z, w, p, r)
                await self._send_cart_pose(x, y, z, w, p, r)
                await self._send_gripper(self.gripper_close_width, self.gripper_force)
                await self._send_cart_pose(x, y, z + _TRAVEL_Z, w, p, r)

            else:
                self.get_logger().warn(f"[EXECUTE_ROTATION] unknown step kind '{kind}' — skipped")

    async def execute_task(self):
        await self._run(self._base_handlers())
