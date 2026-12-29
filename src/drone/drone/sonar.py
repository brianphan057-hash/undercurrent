import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Range
from std_msgs.msg import String


class SonarNode(Node):
    """Publishes forward/obstacle sonar range and adapts ping rate to tether state."""

    def __init__(self) -> None:
        super().__init__("sonar")
        self.declare_parameter("frame_id", "sonar_link")
        self.declare_parameter("min_range_m", 0.3)
        self.declare_parameter("max_range_m", 30.0)
        self.declare_parameter("fov_rad", 0.45)

        self._frame_id = str(self.get_parameter("frame_id").value)
        self._min_range_m = float(self.get_parameter("min_range_m").value)
        self._max_range_m = float(self.get_parameter("max_range_m").value)
        self._fov_rad = float(self.get_parameter("fov_rad").value)

        self.tether_state = "ATTACHED"
        self._current_period = 0.0

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.range_pub = self.create_publisher(Range, "/sensors/sonar/range_m", 10)
        self.status_pub = self.create_publisher(String, "/sensors/sonar/status", latch_qos)
        self.create_subscription(String, "/tether/state", self._on_tether_state, latch_qos)

        self._timer = None
        self._apply_ping_rate()

    def _on_tether_state(self, msg: String) -> None:
        state = msg.data.strip().upper() or "ATTACHED"
        if state != self.tether_state:
            self.tether_state = state
            self._apply_ping_rate()

    def _apply_ping_rate(self) -> None:
        if self.tether_state == "DOCKING":
            hz = 10.0
        elif self.tether_state == "DETACHED":
            hz = 5.0
        else:
            hz = 2.0

        period = 1.0 / hz
        if abs(period - self._current_period) < 1e-6 and self._timer is not None:
            return
        if self._timer is not None:
            self._timer.cancel()
        self._current_period = period
        self._timer = self.create_timer(period, self._ping)

    def _read_range_m(self) -> float:
        return 12.0

    def _ping(self) -> None:
        dist = self._read_range_m()
        valid = self._min_range_m <= dist <= self._max_range_m

        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = self._fov_rad
        msg.min_range = self._min_range_m
        msg.max_range = self._max_range_m
        msg.range = float(dist) if valid else float("nan")
        self.range_pub.publish(msg)

        status = String()
        status.data = f"{'OK' if valid else 'INVALID'}|STATE={self.tether_state}|HZ={1.0/self._current_period:.1f}"
        self.status_pub.publish(status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SonarNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
