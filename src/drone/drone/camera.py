import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String


class CameraNode(Node):
    """Manages optical camera capture, forward light bars, and tether duty cycling."""

    def __init__(self) -> None:
        super().__init__("camera")
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("tethered_fps", 15.0)
        self.declare_parameter("untethered_fps", 5.0)
        self.declare_parameter("stale_timeout_sec", 1.0)
        self.declare_parameter("frame_width", 320)
        self.declare_parameter("frame_height", 240)
        self.declare_parameter("allow_synthetic_stub", False)

        self._frame_id = str(self.get_parameter("frame_id").value)
        self._tethered_fps = float(self.get_parameter("tethered_fps").value)
        self._untethered_fps = float(self.get_parameter("untethered_fps").value)
        self._stale_timeout_sec = float(self.get_parameter("stale_timeout_sec").value)
        self._frame_width = int(self.get_parameter("frame_width").value)
        self._frame_height = int(self.get_parameter("frame_height").value)
        self._allow_synthetic_stub = bool(self.get_parameter("allow_synthetic_stub").value)

        self.tether_state = "ATTACHED"
        self._last_frame_time = None
        self._current_period = 0.0

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._last_frame_shape = ""

        if self._allow_synthetic_stub:
            self.image_pub = self.create_publisher(Image, "/sensors/camera/image_raw", 10)
            self.image_sub = None
        else:
            self.image_pub = None
            self.image_sub = self.create_subscription(
                Image, "/sensors/camera/image_raw", self._on_real_frame, 10
            )
        self.light_pub = self.create_publisher(Float32, "/lights/level", latch_qos)
        self.status_pub = self.create_publisher(String, "/sensors/camera/status", latch_qos)
        self.create_subscription(String, "/tether/state", self._on_tether_state, latch_qos)

        self._timer = None
        self._apply_rate_for_state()
        self._health_timer = self.create_timer(0.5, self._publish_health)

    def _on_tether_state(self, msg: String) -> None:
        state = msg.data.strip().upper() or "ATTACHED"
        if state != self.tether_state:
            self.tether_state = state
            self._apply_rate_for_state()

    def _apply_rate_for_state(self) -> None:
        detached = self.tether_state == "DETACHED"
        fps = self._untethered_fps if detached else self._tethered_fps
        period = 1.0 / max(fps, 0.5)

        light_msg = Float32()
        light_msg.data = 0.35 if detached else 1.0
        self.light_pub.publish(light_msg)

        if not self._allow_synthetic_stub:
            return

        if abs(period - self._current_period) < 1e-6 and self._timer is not None:
            return
        if self._timer is not None:
            self._timer.cancel()
        self._current_period = period
        self._timer = self.create_timer(period, self._capture_and_publish)

    def _on_real_frame(self, msg: Image) -> None:
        if msg.width > 0 and msg.height > 0:
            self._last_frame_time = self.get_clock().now()
            self._last_frame_shape = f"{msg.width}x{msg.height}"

    def _build_stub_frame(self) -> np.ndarray:
        h = max(self._frame_height, 1)
        w = max(self._frame_width, 1)
        frame = np.zeros((h, w, 3), dtype=np.uint8)
        frame[:, : w // 2, 0] = 40
        frame[:, w // 2 :, 2] = 90
        return frame

    def _read_frame(self) -> Image | None:
        if not self._allow_synthetic_stub:
            return None

        frame = self._build_stub_frame()
        h, w, channels = frame.shape

        msg = Image()
        msg.header.frame_id = self._frame_id
        msg.height = h
        msg.width = w
        msg.encoding = "rgb8"
        msg.is_bigendian = 0
        msg.step = w * channels
        msg.data = frame.tobytes()
        return msg

    def _capture_and_publish(self) -> None:
        if self.image_pub is None:
            return
        # Never interleave synthetic stub frames with a real camera publisher
        # (for example ros_gz_bridge running in WSL alongside Windows RViz2).
        if self.count_publishers("/sensors/camera/image_raw") > 1:
            return
        msg = self._read_frame()
        if msg is None:
            return
        now = self.get_clock().now()
        msg.header.stamp = now.to_msg()
        self._last_frame_time = now
        self._last_frame_shape = f"{msg.width}x{msg.height}"
        self.image_pub.publish(msg)

    def _publish_health(self) -> None:
        now = self.get_clock().now()
        if self._last_frame_time is None:
            status = f"NO_FRAME|STATE={self.tether_state}"
        else:
            age = (now - self._last_frame_time).nanoseconds / 1e9
            res = f"|{self._last_frame_shape}" if self._last_frame_shape else ""
            status = (
                f"STALE:{age:.2f}s|STATE={self.tether_state}{res}"
                if age > self._stale_timeout_sec
                else f"OK|STATE={self.tether_state}{res}"
            )
        out = String()
        out.data = status
        self.status_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
