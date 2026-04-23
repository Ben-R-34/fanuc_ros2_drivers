"""
Robot Task Node — Two-robot alternating dice pip sequence
=========================================================
Robot 1 (partner): finds pips 1 → 3 → 5, always places on conveyor.
Robot 2 (this robot): finds pips 2 → 4 → 6, places on conveyor for
  cycles 0-1, places at final home position on cycle 2 (pip 6).

Sequence
--------
R1 cycle 0 : initial pick from dice_pose → find pip 1 → conveyor → start conveyor fwd
R2 cycle 0 : own sensor trips → stop conveyor → pick from conveyor → find pip 2
               → conveyor → start conveyor rev → R1 sensor trips
R1 cycle 1 : own sensor trips → stop conveyor → pick from conveyor → find pip 3 → ...
R2 cycle 1 : find pip 4 → ...
R1 cycle 2 : find pip 5 → conveyor → wait for R2 sensor → done
R2 cycle 2 : find pip 6 → place at final home position → done

Safety
------
- Home joint pose between every horizontal cartesian move.
- Approach heights at every target location.
- Camera access is exclusive via Modbus (same handshake as before).
- max_retries guards the pip-search rotation loop.

Modbus coordination
-------------------
- Each robot writes its SENSOR_TRIPPED coil when its proximity sensor fires.
- The other robot polls that coil in WAIT_OTHER_SENSOR and clears it on receipt.
- Robot state register is updated on every transition.
"""

import asyncio
import threading
import time
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor

from fanuc_interfaces.action import CartPose, JointPose, OnRobotGripper, Conveyor
from fanuc_interfaces.msg import ProxReadings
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
# Shared state enum
# ---------------------------------------------------------------------------

class State(Enum):
    IDLE                 = auto()
    MOVE_HOME            = auto()

    # ── R1 cycle 0 only: initial pickup from dice_pose ───────────────────
    OPEN_GRIPPER         = auto()
    APPROACH_DICE        = auto()
    DESCEND_DICE         = auto()
    GRAB_DICE            = auto()
    ASCEND_FROM_DICE     = auto()

    # ── All cycles except R1 cycle 0: wait for conveyor, pick up ─────────
    WAIT_OWN_SENSOR      = auto()   # wait for this robot's prox sensor
    STOP_CONVEYOR        = auto()
    OPEN_GRIPPER_CV      = auto()
    APPROACH_CV_PICKUP   = auto()
    DESCEND_CV_PICKUP    = auto()
    GRAB_FROM_CONVEYOR   = auto()
    ASCEND_CV_PICKUP     = auto()

    # ── Camera inspection loop (shared) ──────────────────────────────────
    SAFE_HOME_TO_CAMERA  = auto()
    WAIT_FOR_CAMERA      = auto()
    CLAIM_CAMERA         = auto()
    APPROACH_CAMERA      = auto()
    DESCEND_TO_CAMERA    = auto()
    INSPECT_AT_CAMERA    = auto()
    ASCEND_FROM_CAMERA   = auto()
    RELEASE_CAMERA       = auto()
    CHECK_PIP_RESULT     = auto()

    # ── Rotation retry (shared) ───────────────────────────────────────────
    SAFE_HOME_TO_SETDOWN = auto()
    APPROACH_SETDOWN     = auto()
    DESCEND_SETDOWN      = auto()
    RELEASE_SETDOWN      = auto()
    ASCEND_SETDOWN       = auto()
    ROTATE_DICE          = auto()

    # ── Conveyor drop + wait for other robot's sensor ─────────────────────
    SAFE_HOME_TO_CV_DROP = auto()
    APPROACH_CV_DROP     = auto()
    DESCEND_CV_DROP      = auto()
    RELEASE_CV_DROP      = auto()
    ASCEND_CV_DROP       = auto()
    START_CONVEYOR       = auto()
    WAIT_OTHER_SENSOR    = auto()

    # ── R2 cycle 2 only: final placement ──────────────────────────────────
    SAFE_HOME_TO_FINAL   = auto()
    APPROACH_FINAL_HOME  = auto()
    DESCEND_FINAL_HOME   = auto()
    RELEASE_FINAL        = auto()
    ASCEND_FINAL_HOME    = auto()

    ADVANCE_CYCLE        = auto()
    FINAL_HOME           = auto()
    COMPLETE             = auto()
    ERROR                = auto()


# ---------------------------------------------------------------------------
# Base class — all helpers and shared state handlers
# ---------------------------------------------------------------------------

class RobotTaskBase(Node):

    # Subclasses set these in __init__ before calling super().__init__
    _PIP_SEQUENCE     = []     # e.g. [1, 3, 5] or [2, 4, 6]
    _CONVEYOR_DIR     = 'forward'   # direction when this robot starts conveyor
    _FIRST_STATE_AFTER_HOME = State.OPEN_GRIPPER  # R1 uses OPEN_GRIPPER, R2 uses WAIT_OWN_SENSOR

    def __init__(self, node_name: str):
        super().__init__(node_name)
        self._declare_parameters()
        self._create_action_clients()
        self._create_subscriptions()

        self.state           = State.IDLE
        self._cycle          = 0
        self._retry_count    = 0
        self._last_pip_count = 0
        self._cart_distance_left = 0.0
        self._shutdown_event = threading.Event()
        self._latest_prox    = ProxReadings()
        self._current_pickup_pose = {}   # set when we pick up dice; used for setdown during retry

        self._modbus = RobotModbusClient(
            host=self.get_parameter('modbus_host').value,
            port=self.get_parameter('modbus_port').value,
            robot_index=self.get_parameter('robot_index').value,
        )

        self.get_logger().info(
            f"{node_name} ready — "
            f"robot_index={self.robot_index}  pip_sequence={self._PIP_SEQUENCE}"
        )

    # ------------------------------------------------------------------
    # Parameters
    # ------------------------------------------------------------------

    def _declare_parameters(self):
        self.declare_parameter('robot_name',             'bunsen')
        self.declare_parameter('robot_index',            1)
        self.declare_parameter('conveyor_ns',            'bunsen')   # shared conveyor namespace
        self.declare_parameter('prox_sensor_side',       'left')     # 'left' or 'right'
        self.declare_parameter('approach_height_offset', 100.0)
        self.declare_parameter('camera_settle_time',     1.0)
        self.declare_parameter('capture_timeout',        10.0)
        self.declare_parameter('camera_poll_interval',   0.5)
        self.declare_parameter('camera_claim_delay',     0.1)
        self.declare_parameter('gripper_settle_time',    2.0)
        self.declare_parameter('max_retries',            6)
        self.declare_parameter('sensor_poll_interval',   0.2)
        self.declare_parameter('modbus_host',            'localhost')
        self.declare_parameter('modbus_port',            502)

        # Dice initial pickup pose (R1 cycle 0 only)
        self.declare_parameter('dice_x',   454.079)
        self.declare_parameter('dice_y',    -1.565)
        self.declare_parameter('dice_z',  -116.954)
        self.declare_parameter('dice_w',   179.0)
        self.declare_parameter('dice_p',     0.0)
        self.declare_parameter('dice_r',     0.0)

        # Conveyor pickup pose (this robot's end of conveyor)
        self.declare_parameter('conveyor_pickup_x',  300.0)
        self.declare_parameter('conveyor_pickup_y',  500.0)
        self.declare_parameter('conveyor_pickup_z', -100.0)
        self.declare_parameter('conveyor_pickup_w',  180.0)
        self.declare_parameter('conveyor_pickup_p',    0.0)
        self.declare_parameter('conveyor_pickup_r',    0.0)

        # Conveyor drop pose (toward the other robot)
        self.declare_parameter('conveyor_drop_x',  400.0)
        self.declare_parameter('conveyor_drop_y',  600.0)
        self.declare_parameter('conveyor_drop_z', -100.0)
        self.declare_parameter('conveyor_drop_w',  180.0)
        self.declare_parameter('conveyor_drop_p',    0.0)
        self.declare_parameter('conveyor_drop_r',    0.0)

        # Final home pose (R2 cycle 2 — pip 6 resting location)
        self.declare_parameter('final_home_x',  200.0)
        self.declare_parameter('final_home_y',  400.0)
        self.declare_parameter('final_home_z', -100.0)
        self.declare_parameter('final_home_w',  180.0)
        self.declare_parameter('final_home_p',    0.0)
        self.declare_parameter('final_home_r',    0.0)

        # Camera
        self.declare_parameter('camera_x',  516.265)
        self.declare_parameter('camera_y', -963.244)
        self.declare_parameter('camera_z',  921.766)
        self.declare_parameter('camera_w',   -2.3)
        self.declare_parameter('camera_p',  -87.916)
        self.declare_parameter('camera_r',   90.260)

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
    def dice_pose(self):
        return {k: self.get_parameter(f'dice_{k}').value for k in ('x','y','z','w','p','r')}

    @property
    def conveyor_pickup_pose(self):
        return {k: self.get_parameter(f'conveyor_pickup_{k}').value for k in ('x','y','z','w','p','r')}

    @property
    def conveyor_drop_pose(self):
        return {k: self.get_parameter(f'conveyor_drop_{k}').value for k in ('x','y','z','w','p','r')}

    @property
    def final_home_pose(self):
        return {k: self.get_parameter(f'final_home_{k}').value for k in ('x','y','z','w','p','r')}

    @property
    def camera_pose(self):
        return {k: self.get_parameter(f'camera_{k}').value for k in ('x','y','z','w','p','r')}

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

    @property
    def approach_offset(self):
        return self.get_parameter('approach_height_offset').value

    @property
    def gripper_settle_time(self):
        return self.get_parameter('gripper_settle_time').value

    @property
    def _target_pip(self) -> int:
        return self._PIP_SEQUENCE[self._cycle]

    # ------------------------------------------------------------------
    # Action clients
    # ------------------------------------------------------------------

    def _create_action_clients(self):
        robot_ns   = self.get_parameter('robot_name').value
        conveyor_ns = self.get_parameter('conveyor_ns').value
        self._cart_client     = ActionClient(self, CartPose,       f'/{robot_ns}/cartesian_pose')
        self._joint_client    = ActionClient(self, JointPose,      f'/{robot_ns}/joint_pose')
        self._gripper_client  = ActionClient(self, OnRobotGripper, f'/{robot_ns}/onrobot_gripper')
        self._conveyor_client = ActionClient(self, Conveyor,       f'/{conveyor_ns}/conveyor')

    def _create_subscriptions(self):
        robot_ns = self.get_parameter('robot_name').value
        self._prox_sub = self.create_subscription(
            ProxReadings,
            f'/{robot_ns}/prox_readings',
            self._prox_callback,
            10,
        )

    def _prox_callback(self, msg: ProxReadings):
        self._latest_prox = msg

    @property
    def _own_sensor_active(self) -> bool:
        side = self.get_parameter('prox_sensor_side').value
        return bool(getattr(self._latest_prox, side, False))

    # ------------------------------------------------------------------
    # Async bridge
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
        await loop.run_in_executor(None, self._conveyor_client.wait_for_server)
        self.get_logger().info("All action servers ready")

    # ------------------------------------------------------------------
    # Movement helpers
    # ------------------------------------------------------------------

    async def _send_cart_pose(self, x, y, z, w=200.0, p=200.0, r=200.0):
        self.get_logger().info(
            f"  CartPose  x={x:.1f} y={y:.1f} z={z:.1f} w={w:.1f} p={p:.1f} r={r:.1f}"
        )
        goal = CartPose.Goal()
        goal.x, goal.y, goal.z = float(x), float(y), float(z)
        goal.w, goal.p, goal.r = float(w), float(p), float(r)
        self._cart_distance_left = float('inf')
        goal_handle = await self._await_future(
            self._cart_client.send_goal_async(goal, feedback_callback=self._cart_feedback)
        )
        if not goal_handle.accepted:
            raise RuntimeError("CartPose goal rejected")
        result = await self._await_future(goal_handle.get_result_async())
        if not result.result.success:
            raise RuntimeError("CartPose failed")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._wait_cart_arrived)

    async def _send_joint_pose(self, joints):
        self.get_logger().info(f"  JointPose  {[f'{v:.1f}' for v in joints]}")
        goal = JointPose.Goal()
        goal.joint1, goal.joint2, goal.joint3 = float(joints[0]), float(joints[1]), float(joints[2])
        goal.joint4, goal.joint5, goal.joint6 = float(joints[3]), float(joints[4]), float(joints[5])
        goal_handle = await self._await_future(
            self._joint_client.send_goal_async(goal, feedback_callback=self._joint_feedback)
        )
        if not goal_handle.accepted:
            raise RuntimeError("JointPose goal rejected")
        result = await self._await_future(goal_handle.get_result_async())
        if not result.result.success:
            raise RuntimeError("JointPose failed")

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
                    error[0] = RuntimeError("OnRobotGripper failed")
            except Exception as exc:
                error[0] = exc
            finally:
                time.sleep(self.gripper_settle_time)
                done.set()

        def _on_goal_accepted(future):
            try:
                gh = future.result()
                if not gh.accepted:
                    error[0] = RuntimeError("OnRobotGripper goal rejected")
                    done.set()
                    return
                gh.get_result_async().add_done_callback(_on_result)
            except Exception as exc:
                error[0] = exc
                done.set()

        self._gripper_client.send_goal_async(goal).add_done_callback(_on_goal_accepted)
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, done.wait)
        if error[0]:
            raise error[0]

    async def _send_conveyor(self, command: str):
        self.get_logger().info(f"  Conveyor  command={command}")
        goal = Conveyor.Goal()
        goal.command = command
        goal_handle = await self._await_future(
            self._conveyor_client.send_goal_async(goal)
        )
        if not goal_handle.accepted:
            raise RuntimeError(f"Conveyor goal '{command}' rejected")
        result = await self._await_future(goal_handle.get_result_async())
        if not result.result.success:
            raise RuntimeError(f"Conveyor '{command}' failed")

    # ------------------------------------------------------------------
    # Feedback / arrival
    # ------------------------------------------------------------------

    def _cart_feedback(self, feedback_msg):
        d = feedback_msg.feedback.distance_left
        self._cart_distance_left = float(max(d)) if hasattr(d, '__len__') and d else float(d)

    def _joint_feedback(self, feedback_msg):
        pass

    def _wait_cart_arrived(self, threshold=2.0, timeout=10.0, stale_after=2.0):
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
                self.get_logger().warn(f"cart arrival stale ({d:.1f}mm) — proceeding")
                return
            if time.time() > deadline:
                self.get_logger().warn(f"cart arrival timeout ({d:.1f}mm) — proceeding")
                return
            time.sleep(0.05)

    # ------------------------------------------------------------------
    # Modbus helpers (blocking, called via run_in_executor)
    # ------------------------------------------------------------------

    def _mb_set_state(self, val):
        try:
            self._modbus.set_state(val)
        except Exception as e:
            self.get_logger().warn(f"Modbus set_state: {e}")

    def _mb_set_ready(self, val):
        try:
            self._modbus.set_ready(val)
        except Exception as e:
            self.get_logger().warn(f"Modbus set_ready: {e}")

    def _mb_release_camera(self):
        try:
            self._modbus.release_camera()
        except Exception as e:
            self.get_logger().warn(f"Modbus release_camera: {e}")

    def _mb_set_pip_done(self, pip):
        try:
            self._modbus.set_pip_done(pip)
        except Exception as e:
            self.get_logger().warn(f"Modbus set_pip_done: {e}")

    def _mb_wait_camera_free(self):
        poll = self.get_parameter('camera_poll_interval').value
        while not self._shutdown_event.is_set():
            if not self._modbus.other_robot_has_camera():
                return
            self.get_logger().info("  waiting — other robot has camera")
            time.sleep(poll)

    def _mb_claim_camera(self) -> bool:
        self._modbus.claim_camera()
        time.sleep(self.get_parameter('camera_claim_delay').value)
        if self._modbus.camera_collision():
            self._modbus.release_camera()
            return False
        return True

    def _mb_request_capture_and_wait(self) -> int:
        timeout = self.get_parameter('capture_timeout').value
        poll    = self.get_parameter('camera_poll_interval').value
        self._modbus.request_capture()
        deadline = time.time() + timeout
        while not self._shutdown_event.is_set():
            if not self._modbus.is_capture_pending():
                return self._modbus.read_pip_result()
            if time.time() > deadline:
                self.get_logger().warn(f"Capture timeout after {timeout:.0f}s")
                return 0
            time.sleep(poll)
        return 0

    def _mb_poll_own_sensor(self):
        """Block until this robot's proximity sensor fires, then write Modbus coil."""
        poll = self.get_parameter('sensor_poll_interval').value
        while not self._shutdown_event.is_set():
            if self._own_sensor_active:
                try:
                    self._modbus.set_own_sensor_tripped(True)
                except Exception as e:
                    self.get_logger().warn(f"Modbus set_own_sensor: {e}")
                return
            time.sleep(poll)

    def _mb_poll_other_sensor(self):
        """Block until the other robot's SENSOR_TRIPPED coil is set, then acknowledge."""
        poll = self.get_parameter('sensor_poll_interval').value
        while not self._shutdown_event.is_set():
            if self._modbus.is_other_sensor_tripped():
                self._modbus.clear_other_sensor()
                return
            time.sleep(poll)

    # ------------------------------------------------------------------
    # Pose helper
    # ------------------------------------------------------------------

    def _approach(self, pose: dict) -> dict:
        return {**pose, 'z': pose['z'] + self.approach_offset}

    # ------------------------------------------------------------------
    # Shared state handlers
    # ------------------------------------------------------------------

    async def _handle_idle(self):
        self._cycle       = 0
        self._retry_count = 0
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_IDLE)
        return State.MOVE_HOME

    async def _handle_move_home(self):
        self.get_logger().info("[MOVE_HOME]")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_HOMING)
        await self._send_joint_pose(self.home_joints)
        await loop.run_in_executor(None, self._mb_set_ready, True)
        return self._FIRST_STATE_AFTER_HOME

    # ── Conveyor arrival + pickup ─────────────────────────────────────

    async def _handle_wait_own_sensor(self):
        self.get_logger().info(
            f"[WAIT_OWN_SENSOR] Waiting for conveyor proximity sensor "
            f"(side={self.get_parameter('prox_sensor_side').value})"
        )
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_poll_own_sensor)
        return State.STOP_CONVEYOR

    async def _handle_stop_conveyor(self):
        self.get_logger().info("[STOP_CONVEYOR]")
        await self._send_conveyor('stop')
        return State.OPEN_GRIPPER_CV

    async def _handle_open_gripper_cv(self):
        self.get_logger().info("[OPEN_GRIPPER_CV]")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_PICKING)
        await self._send_gripper(self.gripper_open_width, force=30)
        return State.APPROACH_CV_PICKUP

    async def _handle_approach_cv_pickup(self):
        self.get_logger().info("[APPROACH_CV_PICKUP]")
        self._current_pickup_pose = self.conveyor_pickup_pose
        await self._send_cart_pose(**self._approach(self.conveyor_pickup_pose))
        return State.DESCEND_CV_PICKUP

    async def _handle_descend_cv_pickup(self):
        self.get_logger().info("[DESCEND_CV_PICKUP]")
        await self._send_cart_pose(**self.conveyor_pickup_pose)
        return State.GRAB_FROM_CONVEYOR

    async def _handle_grab_from_conveyor(self):
        self.get_logger().info("[GRAB_FROM_CONVEYOR]")
        await self._send_gripper(self.gripper_close_width, self.gripper_force)
        return State.ASCEND_CV_PICKUP

    async def _handle_ascend_cv_pickup(self):
        self.get_logger().info("[ASCEND_CV_PICKUP]")
        await self._send_cart_pose(**self._approach(self.conveyor_pickup_pose))
        return State.SAFE_HOME_TO_CAMERA

    # ── Camera loop ───────────────────────────────────────────────────

    async def _handle_safe_home_to_camera(self):
        self.get_logger().info("[SAFE_HOME_TO_CAMERA]")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_TO_CAMERA)
        await self._send_joint_pose(self.home_joints)
        return State.WAIT_FOR_CAMERA

    async def _handle_wait_for_camera(self):
        self.get_logger().info("[WAIT_FOR_CAMERA]")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_wait_camera_free)
        return State.CLAIM_CAMERA

    async def _handle_claim_camera(self):
        loop = asyncio.get_running_loop()
        claimed = await loop.run_in_executor(None, self._mb_claim_camera)
        if not claimed:
            self.get_logger().info("[CLAIM_CAMERA] collision — retrying")
            return State.WAIT_FOR_CAMERA
        self.get_logger().info("[CLAIM_CAMERA] camera claimed")
        return State.APPROACH_CAMERA

    async def _handle_approach_camera(self):
        self.get_logger().info("[APPROACH_CAMERA]")
        await self._send_cart_pose(**self._approach(self.camera_pose))
        return State.DESCEND_TO_CAMERA

    async def _handle_descend_to_camera(self):
        self.get_logger().info("[DESCEND_TO_CAMERA]")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_INSPECTING)
        await self._send_cart_pose(**self.camera_pose)
        return State.INSPECT_AT_CAMERA

    async def _handle_inspect_at_camera(self):
        loop = asyncio.get_running_loop()
        settle = self.get_parameter('camera_settle_time').value
        if settle > 0:
            await loop.run_in_executor(None, time.sleep, settle)
        self.get_logger().info(
            f"[INSPECT_AT_CAMERA] requesting capture "
            f"(cycle={self._cycle}  target_pip={self._target_pip})"
        )
        self._last_pip_count = await loop.run_in_executor(
            None, self._mb_request_capture_and_wait
        )
        self.get_logger().info(
            f"[INSPECT_AT_CAMERA] result={self._last_pip_count}  target={self._target_pip}"
        )
        return State.ASCEND_FROM_CAMERA

    async def _handle_ascend_from_camera(self):
        self.get_logger().info("[ASCEND_FROM_CAMERA]")
        await self._send_cart_pose(**self._approach(self.camera_pose))
        return State.RELEASE_CAMERA

    async def _handle_release_camera(self):
        self.get_logger().info("[RELEASE_CAMERA]")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_release_camera)
        return State.CHECK_PIP_RESULT

    async def _handle_check_pip_result(self):
        if self._last_pip_count == self._target_pip:
            self.get_logger().info(
                f"[CHECK_PIP_RESULT] correct pip {self._last_pip_count} found"
            )
            loop = asyncio.get_running_loop()
            await loop.run_in_executor(None, self._mb_set_pip_done, self._last_pip_count)
            return self._next_state_after_pip_found()

        self._retry_count += 1
        self.get_logger().info(
            f"[CHECK_PIP_RESULT] pip={self._last_pip_count} != {self._target_pip} "
            f"— retry {self._retry_count}/{self.get_parameter('max_retries').value}"
        )
        if self._retry_count >= self.get_parameter('max_retries').value:
            self.get_logger().error("[CHECK_PIP_RESULT] max_retries reached")
            return State.ERROR
        return State.SAFE_HOME_TO_SETDOWN

    def _next_state_after_pip_found(self) -> State:
        """Overridden by Robot2TaskNode for the last cycle (final home placement)."""
        return State.SAFE_HOME_TO_CV_DROP

    # ── Rotation retry ────────────────────────────────────────────────

    async def _handle_safe_home_to_setdown(self):
        self.get_logger().info("[SAFE_HOME_TO_SETDOWN]")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_RETRY)
        await self._send_joint_pose(self.home_joints)
        return State.APPROACH_SETDOWN

    async def _handle_approach_setdown(self):
        self.get_logger().info("[APPROACH_SETDOWN]")
        await self._send_cart_pose(**self._approach(self._current_pickup_pose))
        return State.DESCEND_SETDOWN

    async def _handle_descend_setdown(self):
        self.get_logger().info("[DESCEND_SETDOWN]")
        await self._send_cart_pose(**self._current_pickup_pose)
        return State.RELEASE_SETDOWN

    async def _handle_release_setdown(self):
        self.get_logger().info("[RELEASE_SETDOWN]")
        await self._send_gripper(self.gripper_open_width, force=30)
        return State.ASCEND_SETDOWN

    async def _handle_ascend_setdown(self):
        self.get_logger().info("[ASCEND_SETDOWN]")
        await self._send_cart_pose(**self._approach(self._current_pickup_pose))
        return State.ROTATE_DICE

    async def _handle_rotate_dice(self):
        """
        Placeholder — insert partner's rotation algorithm here.
        Receives current pip and target pip; applies the required rotation.
        After this, re-pick from self._current_pickup_pose.
        """
        self.get_logger().info(
            f"[ROTATE_DICE] current={self._last_pip_count}  "
            f"target={self._target_pip}  (algorithm placeholder)"
        )
        # After rotating, re-open gripper and re-pick from the same pose
        return self._post_rotate_pick_state()

    def _post_rotate_pick_state(self) -> State:
        """Which open-gripper state to return to after rotation."""
        return State.OPEN_GRIPPER_CV   # default; R1 overrides for cycle 0

    # ── Conveyor drop ─────────────────────────────────────────────────

    async def _handle_safe_home_to_cv_drop(self):
        self.get_logger().info("[SAFE_HOME_TO_CV_DROP]")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_TO_CONVEYOR)
        await self._send_joint_pose(self.home_joints)
        return State.APPROACH_CV_DROP

    async def _handle_approach_cv_drop(self):
        self.get_logger().info("[APPROACH_CV_DROP]")
        await self._send_cart_pose(**self._approach(self.conveyor_drop_pose))
        return State.DESCEND_CV_DROP

    async def _handle_descend_cv_drop(self):
        self.get_logger().info("[DESCEND_CV_DROP]")
        await self._send_cart_pose(**self.conveyor_drop_pose)
        return State.RELEASE_CV_DROP

    async def _handle_release_cv_drop(self):
        self.get_logger().info("[RELEASE_CV_DROP]")
        await self._send_gripper(self.gripper_open_width, force=30)
        return State.ASCEND_CV_DROP

    async def _handle_ascend_cv_drop(self):
        self.get_logger().info("[ASCEND_CV_DROP]")
        await self._send_cart_pose(**self._approach(self.conveyor_drop_pose))
        return State.START_CONVEYOR

    async def _handle_start_conveyor(self):
        self.get_logger().info(f"[START_CONVEYOR] direction={self._CONVEYOR_DIR}")
        await self._send_conveyor(self._CONVEYOR_DIR)
        return State.WAIT_OTHER_SENSOR

    async def _handle_wait_other_sensor(self):
        self.get_logger().info("[WAIT_OTHER_SENSOR] waiting for other robot's sensor coil")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_poll_other_sensor)
        return State.ADVANCE_CYCLE

    # ── Cycle management ──────────────────────────────────────────────

    async def _handle_advance_cycle(self):
        self._cycle       += 1
        self._retry_count  = 0
        self.get_logger().info(f"[ADVANCE_CYCLE] cycle → {self._cycle}")
        if self._cycle >= len(self._PIP_SEQUENCE):
            return State.FINAL_HOME
        return State.WAIT_OWN_SENSOR

    # ── Terminal states ───────────────────────────────────────────────

    async def _handle_final_home(self):
        self.get_logger().info("[FINAL_HOME]")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_COMPLETE)
        await self._send_joint_pose(self.home_joints)
        await loop.run_in_executor(None, self._mb_set_ready, False)
        return State.COMPLETE

    async def _handle_error(self):
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_ERROR)
        await loop.run_in_executor(None, self._mb_release_camera)
        self.get_logger().error("[ERROR] task halted")
        return State.ERROR

    # ------------------------------------------------------------------
    # Handler dict (subclasses extend this)
    # ------------------------------------------------------------------

    def _base_handlers(self) -> dict:
        return {
            State.IDLE:                self._handle_idle,
            State.MOVE_HOME:           self._handle_move_home,
            State.WAIT_OWN_SENSOR:     self._handle_wait_own_sensor,
            State.STOP_CONVEYOR:       self._handle_stop_conveyor,
            State.OPEN_GRIPPER_CV:     self._handle_open_gripper_cv,
            State.APPROACH_CV_PICKUP:  self._handle_approach_cv_pickup,
            State.DESCEND_CV_PICKUP:   self._handle_descend_cv_pickup,
            State.GRAB_FROM_CONVEYOR:  self._handle_grab_from_conveyor,
            State.ASCEND_CV_PICKUP:    self._handle_ascend_cv_pickup,
            State.SAFE_HOME_TO_CAMERA: self._handle_safe_home_to_camera,
            State.WAIT_FOR_CAMERA:     self._handle_wait_for_camera,
            State.CLAIM_CAMERA:        self._handle_claim_camera,
            State.APPROACH_CAMERA:     self._handle_approach_camera,
            State.DESCEND_TO_CAMERA:   self._handle_descend_to_camera,
            State.INSPECT_AT_CAMERA:   self._handle_inspect_at_camera,
            State.ASCEND_FROM_CAMERA:  self._handle_ascend_from_camera,
            State.RELEASE_CAMERA:      self._handle_release_camera,
            State.CHECK_PIP_RESULT:    self._handle_check_pip_result,
            State.SAFE_HOME_TO_SETDOWN: self._handle_safe_home_to_setdown,
            State.APPROACH_SETDOWN:    self._handle_approach_setdown,
            State.DESCEND_SETDOWN:     self._handle_descend_setdown,
            State.RELEASE_SETDOWN:     self._handle_release_setdown,
            State.ASCEND_SETDOWN:      self._handle_ascend_setdown,
            State.ROTATE_DICE:         self._handle_rotate_dice,
            State.SAFE_HOME_TO_CV_DROP: self._handle_safe_home_to_cv_drop,
            State.APPROACH_CV_DROP:    self._handle_approach_cv_drop,
            State.DESCEND_CV_DROP:     self._handle_descend_cv_drop,
            State.RELEASE_CV_DROP:     self._handle_release_cv_drop,
            State.ASCEND_CV_DROP:      self._handle_ascend_cv_drop,
            State.START_CONVEYOR:      self._handle_start_conveyor,
            State.WAIT_OTHER_SENSOR:   self._handle_wait_other_sensor,
            State.ADVANCE_CYCLE:       self._handle_advance_cycle,
            State.FINAL_HOME:          self._handle_final_home,
            State.ERROR:               self._handle_error,
        }

    # ------------------------------------------------------------------
    # State machine runner
    # ------------------------------------------------------------------

    async def _run(self, handlers: dict):
        await self._wait_for_servers()
        loop = asyncio.get_running_loop()
        if not await loop.run_in_executor(None, self._modbus.connect):
            self.get_logger().error("Cannot connect to Modbus server — aborting")
            return

        while self.state not in (State.COMPLETE, State.ERROR):
            self.get_logger().info(f"━━━ {self.state.name} ━━━")
            try:
                self.state = await handlers[self.state]()
            except Exception as exc:
                self.get_logger().error(f"Exception in {self.state.name}: {exc}")
                self.state = State.ERROR

        if self.state == State.COMPLETE:
            self.get_logger().info("Task COMPLETE")
        else:
            self.get_logger().error("Task ended in ERROR")
        self._modbus.disconnect()


# ---------------------------------------------------------------------------
# Robot 1 — pips 1, 3, 5  |  initial pick from dice_pose
# ---------------------------------------------------------------------------

class Robot1TaskNode(RobotTaskBase):

    _PIP_SEQUENCE           = [1, 3, 5]
    _CONVEYOR_DIR           = 'forward'
    _FIRST_STATE_AFTER_HOME = State.OPEN_GRIPPER

    def __init__(self):
        super().__init__('robot1_task_node')

    # R1 cycle 0 initial pickup states

    async def _handle_open_gripper(self):
        self.get_logger().info("[OPEN_GRIPPER] initial pick")
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._mb_set_state, ROBOT_STATE_PICKING)
        await self._send_gripper(self.gripper_open_width, force=30)
        return State.APPROACH_DICE

    async def _handle_approach_dice(self):
        self.get_logger().info("[APPROACH_DICE]")
        self._current_pickup_pose = self.dice_pose
        await self._send_cart_pose(**self._approach(self.dice_pose))
        return State.DESCEND_DICE

    async def _handle_descend_dice(self):
        self.get_logger().info("[DESCEND_DICE]")
        await self._send_cart_pose(**self.dice_pose)
        return State.GRAB_DICE

    async def _handle_grab_dice(self):
        self.get_logger().info("[GRAB_DICE]")
        await self._send_gripper(self.gripper_close_width, self.gripper_force)
        return State.ASCEND_FROM_DICE

    async def _handle_ascend_from_dice(self):
        self.get_logger().info("[ASCEND_FROM_DICE]")
        await self._send_cart_pose(**self._approach(self.dice_pose))
        return State.SAFE_HOME_TO_CAMERA

    def _post_rotate_pick_state(self) -> State:
        # Cycle 0: dice is at dice_pose, re-pick with initial gripper sequence
        # Cycles 1+: dice is on conveyor, use conveyor gripper sequence
        return State.OPEN_GRIPPER if self._cycle == 0 else State.OPEN_GRIPPER_CV

    async def execute_task(self):
        handlers = {
            **self._base_handlers(),
            State.OPEN_GRIPPER:    self._handle_open_gripper,
            State.APPROACH_DICE:   self._handle_approach_dice,
            State.DESCEND_DICE:    self._handle_descend_dice,
            State.GRAB_DICE:       self._handle_grab_dice,
            State.ASCEND_FROM_DICE: self._handle_ascend_from_dice,
        }
        await self._run(handlers)


# ---------------------------------------------------------------------------
# Robot 2 — pips 2, 4, 6  |  always picks from conveyor; final home on pip 6
# ---------------------------------------------------------------------------

class Robot2TaskNode(RobotTaskBase):

    _PIP_SEQUENCE           = [2, 4, 6]
    _CONVEYOR_DIR           = 'reverse'
    _FIRST_STATE_AFTER_HOME = State.WAIT_OWN_SENSOR

    def __init__(self):
        super().__init__('robot2_task_node')

    def _next_state_after_pip_found(self) -> State:
        # Last cycle (pip 6): place at final home, not on conveyor
        if self._cycle == len(self._PIP_SEQUENCE) - 1:
            return State.SAFE_HOME_TO_FINAL
        return State.SAFE_HOME_TO_CV_DROP

    # R2 final home placement states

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


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)

    # Peek at robot_index before building the node
    import sys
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
