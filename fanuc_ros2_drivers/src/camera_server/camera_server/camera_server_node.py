"""
Camera Server Node
==================
Handles image capture and pip counting on behalf of both robots.

Capture handshake
-----------------
1. A robot moves into position and sets its CAPTURE_REQUEST coil via Modbus.
2. This node detects the set coil on its polling timer.
3. Image is captured and pips are counted.
4. The pip count (1–6, or 0 on failure) is written to that robot's
   PIP_RESULT holding register.
5. The CAPTURE_REQUEST coil is cleared — this is the robot's signal that
   the result is ready to read.

Only one robot can hold CAMERA_ACTIVE at a time (enforced by the task
nodes), so simultaneous requests should not occur.  If they do, robot 1
is served first.

Requires: pymodbus >= 3.0
    pip install pymodbus

Plug in your pip-detection algorithm in _detect_pip_count().
"""

import time

import rclpy
from rclpy.node import Node

try:
    from pymodbus.client import ModbusTcpClient
    from pymodbus.exceptions import ModbusException
except ImportError as exc:
    raise ImportError("pymodbus >= 3.0 is required: pip install pymodbus") from exc

from modbus_server.register_map import (
    COIL_ROBOT_1_CAPTURE_REQUEST,
    COIL_ROBOT_2_CAPTURE_REQUEST,
    coil_capture_request,
    reg_pip_result,
)


class CameraServerNode(Node):
    """
    Parameters
    ----------
    modbus_host      : str    Modbus server address         (default: localhost)
    modbus_port      : int    Modbus server port            (default: 502)
    poll_interval    : float  Seconds between coil checks   (default: 0.1)
    camera_index     : int    OpenCV camera device index    (default: 0)
    capture_timeout  : float  Max seconds to wait for frame (default: 5.0)
    """

    def __init__(self):
        super().__init__('camera_server_node')
        self.declare_parameter('modbus_host',   'localhost')
        self.declare_parameter('modbus_port',   1502)
        self.declare_parameter('poll_interval', 0.1)
        self.declare_parameter('camera_index',  0)
        self.declare_parameter('capture_timeout', 5.0)

        self._client = ModbusTcpClient(
            self.get_parameter('modbus_host').value,
            port=self.get_parameter('modbus_port').value,
        )
        self._connect_with_retry()

        poll = self.get_parameter('poll_interval').value
        self.create_timer(poll, self._poll)
        self.get_logger().info(
            f"Camera server ready — polling every {poll:.2f}s  "
            f"camera_index={self.get_parameter('camera_index').value}"
        )

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------

    def _connect_with_retry(self, retries: int = 10, delay: float = 1.0):
        for attempt in range(1, retries + 1):
            if self._client.connect():
                self.get_logger().info("Connected to Modbus server")
                return
            self.get_logger().warn(
                f"Modbus connection attempt {attempt}/{retries} failed — retrying in {delay}s"
            )
            time.sleep(delay)
        raise RuntimeError("Could not connect to Modbus server after retries")

    # ------------------------------------------------------------------
    # Polling loop
    # ------------------------------------------------------------------

    def _poll(self):
        """Check capture request coils and serve any pending request."""
        # Robot 1 takes priority if both somehow request simultaneously
        for robot_index in (1, 2):
            coil_addr = coil_capture_request(robot_index)
            result = self._client.read_coils(coil_addr, count=1)
            if result.isError():
                self.get_logger().warn(
                    f"Failed to read capture_request coil for robot {robot_index}"
                )
                continue

            if result.bits[0]:
                self._serve_capture(robot_index)
                return  # handle one robot per poll cycle

    # ------------------------------------------------------------------
    # Capture and write result
    # ------------------------------------------------------------------

    def _serve_capture(self, robot_index: int):
        self.get_logger().info(f"[robot {robot_index}] Capture request received")

        pip_count = self._detect_pip_count()

        self.get_logger().info(
            f"[robot {robot_index}] pip count = {pip_count}"
        )

        # Write pip result to holding register
        reg = reg_pip_result(robot_index)
        write_result = self._client.write_register(reg, pip_count)
        if write_result.isError():
            self.get_logger().error(
                f"[robot {robot_index}] Failed to write pip result to register {reg}"
            )

        # Clear the capture request coil — signals robot that result is ready
        coil_addr = coil_capture_request(robot_index)
        clear_result = self._client.write_coil(coil_addr, False)
        if clear_result.isError():
            self.get_logger().error(
                f"[robot {robot_index}] Failed to clear capture_request coil"
            )

    # ------------------------------------------------------------------
    # Pip detection — replace with real algorithm
    # ------------------------------------------------------------------

    def _detect_pip_count(self) -> int:
        """
        Capture an image and return the pip count (1–6), or 0 on failure.

        Replace this method body with your partner's pip detection algorithm.
        The camera_index parameter selects which OpenCV device to open.

        Example integration:
            import cv2
            from my_vision_pkg import count_pips

            cap = cv2.VideoCapture(self.get_parameter('camera_index').value)
            ret, frame = cap.read()
            cap.release()
            if not ret:
                return 0
            return count_pips(frame)
        """
        # ── Placeholder ───────────────────────────────────────────────
        self.get_logger().warn(
            "Pip detection not yet implemented — returning 0.  "
            "Replace _detect_pip_count() body with the real algorithm."
        )
        return 0
        # ─────────────────────────────────────────────────────────────

    # ------------------------------------------------------------------
    # Shutdown
    # ------------------------------------------------------------------

    def destroy_node(self):
        self._client.close()
        super().destroy_node()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = CameraServerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
