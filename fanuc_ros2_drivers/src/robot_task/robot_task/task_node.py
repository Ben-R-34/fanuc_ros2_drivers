"""
Robot Task Node — Dice Pick → Camera Inspect → Conveyor (two-robot)
====================================================================
Async state machine for one robot in a two-robot system.  Both robots
share a single camera and coordinate access through a Modbus TCP server
(see modbus_server package).

Sequence
--------
Pick dice from dice_pose
  → safe home  (joint pose, safe horizontal transit)
    → wait until other robot is not using camera
      → claim camera
        → move to camera_pose, capture image, detect pips
          → ascend, release camera
            → if pip == desired_pip:
                safe home → conveyor → COMPLETE
              else:
                safe home → set dice back down at dice_pose
                  → rotate (algorithm placeholder — partner's work)
                    → loop back to pick

Safety rules
------------
- The robot always returns to the home joint pose before any horizontal
  cartesian move (dice↔camera, camera↔conveyor, conveyor↔dice).
- At each target location the robot approaches from approach_height_offset
  mm above before descending vertically.
- If max_retries is reached without finding the desired pip face the task
  goes to ERROR rather than looping forever.

Modbus coordination
-------------------
- Camera access is exclusive: each robot checks the other's
  CAMERA_ACTIVE coil before claiming its own.  A brief delay + re-check
  catches the rare simultaneous-claim race condition.
- Robot state is written to the holding register on every state transition
  so the other robot (or an operator HMI) can see what we're doing.

Usage (single robot):
    ros2 run robot_task task_node --ros-args \\
        -p robot_name:=bunsen -p robot_index:=1 \\
        -p desired_pip:=3 \\
        -p dice_x:=454.0 -p dice_y:=0.0  -p dice_z:=-117.0 \\
        -p camera_x:=516.0 -p camera_y:=-963.0 -p camera_z:=922.0 \\
        -p conveyor_x:=400.0 -p conveyor_y:=600.0 -p conveyor_z:=-100.0

Two robots share the same Modbus server; each runs its own task_node
with a different robot_name and robot_index.
"""

import asyncio
import threading
import time
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor

from fanuc_interfaces.action import CartPose, JointPose, OnRobotGripper
from robot_task.modbus_client import RobotModbusClient
from modbus_server.register_map import (
    ROBOT_STATE_IDLE,
    ROBOT_STATE_HOMING,
    ROBOT_STATE_PICKING,
    ROBOT_STATE_TO_CAMERA,
    ROBOT_STATE_INSPECTING,
    ROBOT_STATE_TO_CONVEYOR,
    ROBOT_STATE_RETRY,
    ROBOT_STATE_COMPLETE,
    ROBOT_STATE_ERROR,
)


# ---------------------------------------------------------------------------
# State definitions
# ---------------------------------------------------------------------------

class State(Enum):
    IDLE                   = auto()
    MOVE_HOME              = auto()

    # ── Dice pick-up ─────────────────────────────────────────────────────
    OPEN_GRIPPER           = auto()
    APPROACH_DICE          = auto()
    DESCEND_DICE           = auto()
    GRAB_DICE              = auto()
    ASCEND_FROM_DICE       = auto()

    # ── Safe transit: dice → camera ───────────────────────────────────────
    SAFE_HOME_TO_CAMERA    = auto()

    # ── Camera inspection ─────────────────────────────────────────────────
    WAIT_FOR_CAMERA        = auto()   # poll Modbus until other robot is not using camera
    CLAIM_CAMERA           = auto()   # assert our CAMERA_ACTIVE coil
    APPROACH_CAMERA        = auto()
    DESCEND_TO_CAMERA      = auto()
    INSPECT_AT_CAMERA      = auto()   # capture image → store pip count
    ASCEND_FROM_CAMERA     = auto()   # clear camera area before releasing
    RELEASE_CAMERA         = auto()   # clear our CAMERA_ACTIVE coil

    # ── Decision ──────────────────────────────────────────────────────────
    CHECK_PIP_RESULT       = auto()

    # ── Correct pip → conveyor ────────────────────────────────────────────
    SAFE_HOME_TO_CONVEYOR  = auto()
    APPROACH_CONVEYOR      = auto()
    DESCEND_TO_CONVEYOR    = auto()
    RELEASE_TO_CONVEYOR    = auto()
    ASCEND_FROM_CONVEYOR   = auto()

    # ── Wrong pip → set down and rotate (retry loop) ─────────────────────
    SAFE_HOME_TO_SETDOWN   = auto()
    APPROACH_SETDOWN       = auto()
    DESCEND_SETDOWN        = auto()
    RELEASE_DICE           = auto()
    ASCEND_SETDOWN         = auto()
    ROTATE_DICE            = auto()   # placeholder — partner's algorithm goes here

    FINAL_HOME             = auto()
    COMPLETE               = auto()
    ERROR                  = auto()


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class RobotTaskNode(Node):
    """
    Parameters (all settable via --ros-args -p name:=value or task_config.yaml)
    ---------------------------------------------------------------------------
    robot_name             : str    ROS2 action server namespace    (default: bunsen)
    robot_index            : int    1 or 2 — Modbus slot            (default: 1)
    desired_pip            : int    Target pip face value (1-6)     (default: 1)
    max_retries            : int    Max rotation attempts before ERROR (default: 6)
    approach_height_offset : float  mm above target before descend  (default: 100.0)
    camera_settle_time     : float  Seconds to settle before capture (default: 1.0)
    camera_hold_time       : float  Seconds to hold after capture    (default: 1.0)
    gripper_settle_time    : float  Seconds after gripper command    (default: 2.0)
    camera_poll_interval   : float  Seconds between camera-free checks (default: 0.5)
    camera_claim_delay     : float  Seconds after claiming before collision check (default: 0.1)
    modbus_host            : str    Modbus server address            (default: localhost)
    modbus_port            : int    Modbus server port               (default: 502)

    dice_x/y/z/w/p/r       : float  Dice pickup cartesian pose      — CALIBRATE
    camera_x/y/z/w/p/r     : float  Camera inspection pose          — CALIBRATE
    conveyor_x/y/z/w/p/r   : float  Conveyor deposit pose           — CALIBRATE

    gripper_open_width     : float  Jaw gap when open (mm)          (default: 120)
    gripper_close_width    : float  Jaw gap on object (mm)          (default: 75)
    gripper_force          : float  Grip force in Newtons           (default: 30)

    home_j1..j6            : float  Home joint angles (deg)
    """

    def __init__(self):
        super().__init__('robot_task_node')
        self._declare_parameters()
        self._create_action_clients()

        self.state = State.IDLE
        self._retry_count = 0
        self._last_pip_count = -1       # pip value detected on last inspection
        self._cart_distance_left = 0.0
        self._shutdown_event = threading.Event()

        self._modbus = RobotModbusClient(
            host=self.get_parameter('modbus_host').value,
            port=self.get_parameter('modbus_port').value,
            robot_index=self.get_parameter('robot_index').value,
        )

        self.get_logger().info(
            f"RobotTaskNode ready — robot_index={self.robot_index} "
            f"desired_pip={self.desired_pip}  max_retries={self.max_retries}"
        )

    # ------------------------------------------------------------------
    # Parameters
    # ------------------------------------------------------------------

    def _declare_parameters(self):
        self.declare_parameter('robot_name',             'bunsen')
        self.declare_parameter('robot_index',            1)
        self.declare_parameter('desired_pip',            1)
        self.declare_parameter('max_retries',            6)
        self.declare_parameter('approach_height_offset', 100.0)
        self.declare_parameter('camera_settle_time',     1.0)
        self.declare_parameter('gripper_settle_time',    2.0)
        self.declare_parameter('camera_poll_interval',   0.5)
        self.declare_parameter('camera_claim_delay',     0.1)
        self.declare_parameter('capture_timeout',        10.0)
        self.declare_parameter('modbus_host',            'localhost')
        self.declare_parameter('modbus_port',            502)

        # Dice pickup pose
        self.declare_parameter('dice_x',   454.079)
        self.declare_parameter('dice_y',    -1.565)
        self.declare_parameter('dice_z',  -116.954)
        self.declare_parameter('dice_w',   179.0)
        self.declare_parameter('dice_p',     0.0)
        self.declare_parameter('dice_r',     0.0)

        # Camera inspection pose
        self.declare_parameter('camera_x',  516.265)
        self.declare_parameter('camera_y', -963.244)
        self.declare_parameter('camera_z',  921.766)
        self.declare_parameter('camera_w',   -2.3)
        self.declare_parameter('camera_p',  -87.916)
        self.declare_parameter('camera_r',   90.260)

        # Conveyor deposit pose
        self.declare_parameter('conveyor_x',  400.0)
        self.declare_parameter('conveyor_y',  600.0)
        self.declare_parameter('conveyor_z', -100.0)
        self.declare_parameter('conveyor_w',  180.0)
        self.declare_parameter('conveyor_p',    0.0)
        self.declare_parameter('conveyor_r',    0.0)

        # Gripper
        self.declare_parameter('gripper_open_width',  120.0)
        self.declare_parameter('gripper_close_width',  75.0)
        self.declare_parameter('gripper_force',        30.0)

        # Home joint pose
        self.declare_parameter('home_j1',   0.0)
        self.declare_parameter('home_j2',   0.0)
        self.declare_parameter('home_j3',   0.0)
        self.declare_parameter('home_j4',   0.0)
        self.declare_parameter('home_j5', -90.0)
        self.declare_parameter('home_j6',   0.0)

    # Convenience accessors

    @property
    def robot_index(self):
        return self.get_parameter('robot_index').value

    @property
    def desired_pip(self):
        return self.get_parameter('desired_pip').value

    @property
    def max_retries(self):
        return self.get_parameter('max_retries').value

    @property
    def approach_offset(self):
        return self.get_parameter('approach_height_offset').value

    @property
    def gripper_settle_time(self):
        return self.get_parameter('gripper_settle_time').value

    @property
    def dice_pose(self):
        return {k: self.get_parameter(f'dice_{k}').value for k in ('x', 'y', 'z', 'w', 'p', 'r')}

    @property
    def camera_pose(self):
        return {k: self.get_parameter(f'camera_{k}').value for k in ('x', 'y', 'z', 'w', 'p', 'r')}

    @property
    def conveyor_pose(self):
        return {k: self.get_parameter(f'conveyor_{k}').value for k in ('x', 'y', 'z', 'w', 'p', 'r')}

    @property
    def home_joints(self):
        return [self.get_parameter(f'home_j{i}').value for i in range(1, 7)]

    @property
    def gripper_open_width(self):
        return self.get_parameter('gripper_open_width').value

    @property
    def gripper_close_width(self):
        return self.get_parameter('gripper_close_width').value

    @property
    def gripper_force(self):
        return self.get_parameter('gripper_force').value

    # ------------------------------------------------------------------
    # Action clients
    # ------------------------------------------------------------------

    def _create_action_clients(self):
        ns = self.get_parameter('robot_name').value
        self._cart_client    = ActionClient(self, CartPose,       f'/{ns}/cartesian_pose')
        self._joint_client   = ActionClient(self, JointPose,      f'/{ns}/joint_pose')
        self._gripper_client = ActionClient(self, OnRobotGripper, f'/{ns}/onrobot_gripper')

    # ------------------------------------------------------------------
    # Async bridge: rclpy Future → asyncio awaitable
    # ------------------------------------------------------------------

    async def _await_future(self, rclpy_future):
        done = threading.Event()
        rclpy_future.add_done_callback(lambda _: done.set())
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, done.wait)
        return rclpy_future.result()

    async def _wait_for_servers(self):
        self.get_logger().info("Waiting for action servers...")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._cart_client.wait_for_server)
        await loop.run_in_executor(None, self._joint_client.wait_for_server)
        await loop.run_in_executor(None, self._gripper_client.wait_for_server)
        self.get_logger().info("All action servers ready")

    # ------------------------------------------------------------------
    # Movement helpers
    # ------------------------------------------------------------------

    async def _send_cart_pose(self, x, y, z, w=200.0, p=200.0, r=200.0):
        self.get_logger().info(
            f"  CartPose  x={x:.1f}  y={y:.1f}  z={z:.1f}  "
            f"w={w:.1f}  p={p:.1f}  r={r:.1f}"
        )
        goal = CartPose.Goal()
        goal.x, goal.y, goal.z = float(x), float(y), float(z)
        goal.w, goal.p, goal.r = float(w), float(p), float(r)

        self._cart_distance_left = float('inf')

        goal_handle = await self._await_future(
            self._cart_client.send_goal_async(goal, feedback_callback=self._cart_feedback)
        )
        if not goal_handle.accepted:
            raise RuntimeError("CartPose goal rejected by server")

        result = await self._await_future(goal_handle.get_result_async())
        if not result.result.success:
            raise RuntimeError("CartPose reported failure")

        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._wait_cart_arrived)
        return True

    async def _send_joint_pose(self, joints):
        self.get_logger().info(f"  JointPose  {[f'{v:.1f}' for v in joints]}")
        goal = JointPose.Goal()
        goal.joint1, goal.joint2, goal.joint3 = float(joints[0]), float(joints[1]), float(joints[2])
        goal.joint4, goal.joint5, goal.joint6 = float(joints[3]), float(joints[4]), float(joints[5])

        goal_handle = await self._await_future(
            self._joint_client.send_goal_async(goal, feedback_callback=self._joint_feedback)
        )
        if not goal_handle.accepted:
            raise RuntimeError("JointPose goal rejected by server")

        result = await self._await_future(goal_handle.get_result_async())
        if not result.result.success:
            raise RuntimeError("JointPose reported failure")
        return True

    async def _send_gripper(self, width, force):
        self.get_logger().info(f"  Gripper  width={int(width)}mm  force={int(force)}N")

        done  = threading.Event()
        error = [None]

        goal = OnRobotGripper.Goal()
        goal.width = int(width)
        goal.force = int(force)

        def _on_result(future):
            try:
                result = future.result()
                if not result.result.success:
                    error[0] = RuntimeError("OnRobotGripper reported failure")
            except Exception as exc:
                error[0] = exc
            finally:
                time.sleep(self.gripper_settle_time)
                done.set()

        def _on_goal_accepted(future):
            try:
                goal_handle = future.result()
                if not goal_handle.accepted:
                    error[0] = RuntimeError("OnRobotGripper goal rejected")
                    done.set()
                    return
                goal_handle.get_result_async().add_done_callback(_on_result)
            except Exception as exc:
                error[0] = exc
                done.set()

        self._gripper_client.send_goal_async(goal).add_done_callback(_on_goal_accepted)

        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, done.wait)

        if error[0]:
            raise error[0]
        return True

    # ------------------------------------------------------------------
    # Feedback / arrival
    # ------------------------------------------------------------------

    def _cart_feedback(self, feedback_msg):
        d = feedback_msg.feedback.distance_left
        if hasattr(d, '__len__'):
            self._cart_distance_left = float(max(d)) if len(d) > 0 else 0.0
        else:
            self._cart_distance_left = float(d)

    def _joint_feedback(self, feedback_msg):
        self.get_logger().debug(
            f"JointPose remaining: {feedback_msg.feedback.distance_left}"
        )

    def _wait_cart_arrived(self, threshold: float = 2.0, timeout: float = 10.0,
                           stale_after: float = 2.0):
        deadline     = time.time() + timeout
        last_value   = self._cart_distance_left
        last_changed = time.time()

        while not self._shutdown_event.is_set():
            d = self._cart_distance_left
            if d <= threshold:
                return
            if d != last_value:
                last_value   = d
                last_changed = time.time()
            elif time.time() - last_changed > stale_after:
                self.get_logger().warn(
                    f"_wait_cart_arrived: feedback stale ({d:.1f}mm) — proceeding"
                )
                return
            if time.time() > deadline:
                self.get_logger().warn(
                    f"_wait_cart_arrived: timeout ({d:.1f}mm) — proceeding"
                )
                return
            time.sleep(0.05)

    # ------------------------------------------------------------------
    # Modbus helpers (all blocking, called via run_in_executor)
    # ------------------------------------------------------------------

    def _mb_set_state(self, state_value: int):
        try:
            self._modbus.set_state(state_value)
        except Exception as exc:
            self.get_logger().warn(f"Modbus set_state failed: {exc}")

    def _mb_set_ready(self, ready: bool):
        try:
            self._modbus.set_ready(ready)
        except Exception as exc:
            self.get_logger().warn(f"Modbus set_ready failed: {exc}")

    def _mb_wait_camera_free(self):
        """Block until the other robot's CAMERA_ACTIVE coil is clear."""
        poll = self.get_parameter('camera_poll_interval').value
        while not self._shutdown_event.is_set():
            if not self._modbus.other_robot_has_camera():
                return
            self.get_logger().info("  [camera] waiting — other robot has camera")
            time.sleep(poll)

    def _mb_claim_camera(self) -> bool:
        """
        Claim the camera.  Returns False if a simultaneous-claim collision
        is detected (caller should go back to WAIT_FOR_CAMERA).
        """
        self._modbus.claim_camera()
        time.sleep(self.get_parameter('camera_claim_delay').value)
        if self._modbus.camera_collision():
            self._modbus.release_camera()
            return False
        return True

    def _mb_release_camera(self):
        try:
            self._modbus.release_camera()
        except Exception as exc:
            self.get_logger().warn(f"Modbus release_camera failed: {exc}")

    def _mb_request_capture_and_wait(self) -> int:
        """
        Set our capture request coil, wait for the camera server to clear it,
        then return the pip count from the PIP_RESULT register.
        Returns 0 if the camera server reports failure or timeout occurs.
        """
        timeout = self.get_parameter('capture_timeout').value
        poll    = self.get_parameter('camera_poll_interval').value

        self._modbus.request_capture()

        deadline = time.time() + timeout
        while not self._shutdown_event.is_set():
            if not self._modbus.is_capture_pending():
                return self._modbus.read_pip_result()
            if time.time() > deadline:
                self.get_logger().warn(
                    f"Capture timeout after {timeout:.0f}s — returning 0"
                )
                return 0
            time.sleep(poll)
        return 0

    def _mb_set_pip_done(self, pip: int):
        try:
            self._modbus.set_pip_done(pip)
        except Exception as exc:
            self.get_logger().warn(f"Modbus set_pip_done failed: {exc}")

    # ------------------------------------------------------------------
    # Pose helper
    # ------------------------------------------------------------------

    def _approach(self, pose: dict) -> dict:
        """Return pose with Z raised by approach_height_offset."""
        return {**pose, 'z': pose['z'] + self.approach_offset}

    # ------------------------------------------------------------------
    # State handlers
    # ------------------------------------------------------------------

    async def _handle_idle(self):
        self._retry_count   = 0
        self._last_pip_count = -1
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_IDLE)
        self.get_logger().info(
            f"Starting task — robot_index={self.robot_index}  "
            f"desired_pip={self.desired_pip}  max_retries={self.max_retries}"
        )
        return State.MOVE_HOME

    async def _handle_move_home(self):
        self.get_logger().info("[MOVE_HOME] Moving to home joint pose")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_HOMING)
        await self._send_joint_pose(self.home_joints)
        await loop.run_in_executor(None, self._mb_set_ready, True)
        return State.OPEN_GRIPPER

    # ── Dice pick-up ──────────────────────────────────────────────────

    async def _handle_open_gripper(self):
        self.get_logger().info("[OPEN_GRIPPER] Opening gripper")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_PICKING)
        await self._send_gripper(self.gripper_open_width, force=30)
        return State.APPROACH_DICE

    async def _handle_approach_dice(self):
        self.get_logger().info("[APPROACH_DICE] Moving to approach height above dice")
        await self._send_cart_pose(**self._approach(self.dice_pose))
        return State.DESCEND_DICE

    async def _handle_descend_dice(self):
        self.get_logger().info("[DESCEND_DICE] Descending to dice")
        await self._send_cart_pose(**self.dice_pose)
        return State.GRAB_DICE

    async def _handle_grab_dice(self):
        self.get_logger().info("[GRAB_DICE] Closing gripper on dice")
        await self._send_gripper(self.gripper_close_width, self.gripper_force)
        return State.ASCEND_FROM_DICE

    async def _handle_ascend_from_dice(self):
        self.get_logger().info("[ASCEND_FROM_DICE] Rising to approach height")
        await self._send_cart_pose(**self._approach(self.dice_pose))
        return State.SAFE_HOME_TO_CAMERA

    # ── Safe transit: dice → camera ───────────────────────────────────

    async def _handle_safe_home_to_camera(self):
        self.get_logger().info(
            "[SAFE_HOME_TO_CAMERA] Returning to home before horizontal move to camera"
        )
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_TO_CAMERA)
        await self._send_joint_pose(self.home_joints)
        return State.WAIT_FOR_CAMERA

    # ── Camera coordination ───────────────────────────────────────────

    async def _handle_wait_for_camera(self):
        self.get_logger().info("[WAIT_FOR_CAMERA] Waiting for camera to be free")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_wait_camera_free)
        return State.CLAIM_CAMERA

    async def _handle_claim_camera(self):
        self.get_logger().info("[CLAIM_CAMERA] Claiming camera")
        loop = asyncio.get_running_loop()
        claimed = await loop.run_in_executor(None, self._mb_claim_camera)
        if not claimed:
            self.get_logger().info(
                "[CLAIM_CAMERA] Collision detected — releasing and retrying"
            )
            return State.WAIT_FOR_CAMERA
        self.get_logger().info("[CLAIM_CAMERA] Camera claimed")
        return State.APPROACH_CAMERA

    # ── Camera inspection ─────────────────────────────────────────────

    async def _handle_approach_camera(self):
        self.get_logger().info("[APPROACH_CAMERA] Moving to approach height above camera")
        await self._send_cart_pose(**self._approach(self.camera_pose))
        return State.DESCEND_TO_CAMERA

    async def _handle_descend_to_camera(self):
        self.get_logger().info("[DESCEND_TO_CAMERA] Descending to camera view position")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_INSPECTING)
        await self._send_cart_pose(**self.camera_pose)
        return State.INSPECT_AT_CAMERA

    async def _handle_inspect_at_camera(self):
        loop = asyncio.get_running_loop()

        settle = self.get_parameter('camera_settle_time').value
        if settle > 0:
            self.get_logger().info(
                f"[INSPECT_AT_CAMERA] Settling {settle:.1f}s before requesting capture"
            )
            await loop.run_in_executor(None, time.sleep, settle)

        self.get_logger().info(
            "[INSPECT_AT_CAMERA] Requesting capture from camera server"
        )
        self._last_pip_count = await loop.run_in_executor(
            None, self._mb_request_capture_and_wait
        )

        self.get_logger().info(
            f"[INSPECT_AT_CAMERA] pip result: {self._last_pip_count} "
            f"(desired: {self.desired_pip})"
        )
        return State.ASCEND_FROM_CAMERA

    async def _handle_ascend_from_camera(self):
        self.get_logger().info("[ASCEND_FROM_CAMERA] Rising to approach height")
        await self._send_cart_pose(**self._approach(self.camera_pose))
        return State.RELEASE_CAMERA

    async def _handle_release_camera(self):
        self.get_logger().info("[RELEASE_CAMERA] Releasing camera for other robot")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_release_camera)
        return State.CHECK_PIP_RESULT

    # ── Decision ──────────────────────────────────────────────────────

    async def _handle_check_pip_result(self):
        if self._last_pip_count == self.desired_pip:
            self.get_logger().info(
                f"[CHECK_PIP_RESULT] Correct face detected "
                f"(pip={self._last_pip_count}) — heading to conveyor"
            )
            loop = asyncio.get_running_loop()
            await loop.run_in_executor(None, self._mb_set_pip_done, self._last_pip_count)
            return State.SAFE_HOME_TO_CONVEYOR

        self._retry_count += 1
        self.get_logger().info(
            f"[CHECK_PIP_RESULT] pip={self._last_pip_count} != desired={self.desired_pip} "
            f"— retry {self._retry_count}/{self.max_retries}"
        )
        if self._retry_count >= self.max_retries:
            self.get_logger().error(
                f"[CHECK_PIP_RESULT] max_retries={self.max_retries} reached — ERROR"
            )
            return State.ERROR
        return State.SAFE_HOME_TO_SETDOWN

    # ── Correct pip → conveyor ────────────────────────────────────────

    async def _handle_safe_home_to_conveyor(self):
        self.get_logger().info(
            "[SAFE_HOME_TO_CONVEYOR] Returning to home before horizontal move to conveyor"
        )
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_TO_CONVEYOR)
        await self._send_joint_pose(self.home_joints)
        return State.APPROACH_CONVEYOR

    async def _handle_approach_conveyor(self):
        self.get_logger().info("[APPROACH_CONVEYOR] Moving to approach height above conveyor")
        await self._send_cart_pose(**self._approach(self.conveyor_pose))
        return State.DESCEND_TO_CONVEYOR

    async def _handle_descend_to_conveyor(self):
        self.get_logger().info("[DESCEND_TO_CONVEYOR] Descending to conveyor deposit position")
        await self._send_cart_pose(**self.conveyor_pose)
        return State.RELEASE_TO_CONVEYOR

    async def _handle_release_to_conveyor(self):
        self.get_logger().info("[RELEASE_TO_CONVEYOR] Opening gripper — releasing dice")
        await self._send_gripper(self.gripper_open_width, force=30)
        return State.ASCEND_FROM_CONVEYOR

    async def _handle_ascend_from_conveyor(self):
        self.get_logger().info("[ASCEND_FROM_CONVEYOR] Rising clear of conveyor")
        await self._send_cart_pose(**self._approach(self.conveyor_pose))
        return State.FINAL_HOME

    # ── Wrong pip → set down and rotate ──────────────────────────────

    async def _handle_safe_home_to_setdown(self):
        self.get_logger().info(
            "[SAFE_HOME_TO_SETDOWN] Returning to home before setting dice down"
        )
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_RETRY)
        await self._send_joint_pose(self.home_joints)
        return State.APPROACH_SETDOWN

    async def _handle_approach_setdown(self):
        self.get_logger().info("[APPROACH_SETDOWN] Moving to approach height above dice location")
        await self._send_cart_pose(**self._approach(self.dice_pose))
        return State.DESCEND_SETDOWN

    async def _handle_descend_setdown(self):
        self.get_logger().info("[DESCEND_SETDOWN] Lowering dice to surface")
        await self._send_cart_pose(**self.dice_pose)
        return State.RELEASE_DICE

    async def _handle_release_dice(self):
        self.get_logger().info("[RELEASE_DICE] Opening gripper — releasing dice on surface")
        await self._send_gripper(self.gripper_open_width, force=30)
        return State.ASCEND_SETDOWN

    async def _handle_ascend_setdown(self):
        self.get_logger().info("[ASCEND_SETDOWN] Rising clear of dice")
        await self._send_cart_pose(**self._approach(self.dice_pose))
        return State.ROTATE_DICE

    async def _handle_rotate_dice(self):
        """
        Placeholder for the rotation algorithm.

        When the algorithm is ready, call it here.  It receives the current
        pip count and returns the rotation to apply (degrees or steps).
        The robot then performs that rotation (wrist move or re-grip) before
        looping back to OPEN_GRIPPER to pick the dice up again.

        Example (to be filled in):
            rotation = algorithm.compute_rotation(
                current_pip=self._last_pip_count,
                desired_pip=self.desired_pip,
            )
            await self._apply_rotation(rotation)
        """
        self.get_logger().info(
            f"[ROTATE_DICE] Rotation placeholder — "
            f"current_pip={self._last_pip_count}  desired_pip={self.desired_pip}  "
            f"(algorithm not yet implemented)"
        )
        return State.OPEN_GRIPPER   # loop back to pick the dice up again

    # ── Finish ────────────────────────────────────────────────────────

    async def _handle_final_home(self):
        self.get_logger().info("[FINAL_HOME] Returning to home joint pose")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_COMPLETE)
        await self._send_joint_pose(self.home_joints)
        await loop.run_in_executor(None, self._mb_set_ready, False)
        return State.COMPLETE

    async def _handle_error(self):
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_ERROR)
        await loop.run_in_executor(None, self._mb_release_camera)
        self.get_logger().error("[ERROR] Task halted in error state")
        return State.ERROR

    # ------------------------------------------------------------------
    # Main state machine
    # ------------------------------------------------------------------

    async def execute_task(self):
        await self._wait_for_servers()

        loop = asyncio.get_running_loop()
        if not await loop.run_in_executor(None, self._modbus.connect):
            self.get_logger().error("Could not connect to Modbus server — aborting")
            return

        handlers = {
            State.IDLE:                   self._handle_idle,
            State.MOVE_HOME:              self._handle_move_home,
            State.OPEN_GRIPPER:           self._handle_open_gripper,
            State.APPROACH_DICE:          self._handle_approach_dice,
            State.DESCEND_DICE:           self._handle_descend_dice,
            State.GRAB_DICE:              self._handle_grab_dice,
            State.ASCEND_FROM_DICE:       self._handle_ascend_from_dice,
            State.SAFE_HOME_TO_CAMERA:    self._handle_safe_home_to_camera,
            State.WAIT_FOR_CAMERA:        self._handle_wait_for_camera,
            State.CLAIM_CAMERA:           self._handle_claim_camera,
            State.APPROACH_CAMERA:        self._handle_approach_camera,
            State.DESCEND_TO_CAMERA:      self._handle_descend_to_camera,
            State.INSPECT_AT_CAMERA:      self._handle_inspect_at_camera,
            State.ASCEND_FROM_CAMERA:     self._handle_ascend_from_camera,
            State.RELEASE_CAMERA:         self._handle_release_camera,
            State.CHECK_PIP_RESULT:       self._handle_check_pip_result,
            State.SAFE_HOME_TO_CONVEYOR:  self._handle_safe_home_to_conveyor,
            State.APPROACH_CONVEYOR:      self._handle_approach_conveyor,
            State.DESCEND_TO_CONVEYOR:    self._handle_descend_to_conveyor,
            State.RELEASE_TO_CONVEYOR:    self._handle_release_to_conveyor,
            State.ASCEND_FROM_CONVEYOR:   self._handle_ascend_from_conveyor,
            State.SAFE_HOME_TO_SETDOWN:   self._handle_safe_home_to_setdown,
            State.APPROACH_SETDOWN:       self._handle_approach_setdown,
            State.DESCEND_SETDOWN:        self._handle_descend_setdown,
            State.RELEASE_DICE:           self._handle_release_dice,
            State.ASCEND_SETDOWN:         self._handle_ascend_setdown,
            State.ROTATE_DICE:            self._handle_rotate_dice,
            State.FINAL_HOME:             self._handle_final_home,
            State.ERROR:                  self._handle_error,
        }

        while self.state not in (State.COMPLETE, State.ERROR):
            self.get_logger().info(f"━━━ STATE: {self.state.name} ━━━")
            try:
                self.state = await handlers[self.state]()
            except Exception as exc:
                self.get_logger().error(f"Exception in state {self.state.name}: {exc}")
                self.state = State.ERROR

        if self.state == State.COMPLETE:
            self.get_logger().info("Task COMPLETE: dice delivered to conveyor")
        else:
            self.get_logger().error("Task ended in ERROR state")

        self._modbus.disconnect()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = RobotTaskNode()

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        asyncio.run(node.execute_task())
    except KeyboardInterrupt:
        node.get_logger().info("Task interrupted by user")
    finally:
        node._shutdown_event.set()
        node._modbus.disconnect()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
