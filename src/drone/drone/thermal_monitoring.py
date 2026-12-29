import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String


class ThermalMonitorNode(Node):
    """Monitors sealed thermal zones and publishes peak temperature + status."""

    def __init__(self) -> None:
        super().__init__("thermal_monitoring")
        self.declare_parameter("sample_rate_hz", 2.0)
        self.declare_parameter("tethered_warn_c", 65.0)
        self.declare_parameter("untethered_warn_c", 58.0)
        self.declare_parameter("critical_c", 75.0)

        rate_hz = float(self.get_parameter("sample_rate_hz").value)
        self._tethered_warn_c = float(self.get_parameter("tethered_warn_c").value)
        self._untethered_warn_c = float(self.get_parameter("untethered_warn_c").value)
        self._critical_c = float(self.get_parameter("critical_c").value)

        self.tether_state = "ATTACHED"
        self.peak_temp_c = 0.0
        self._last_status = ""

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.temp_pub = self.create_publisher(Float32, "/sensors/temperature_c", 10)
        self.status_pub = self.create_publisher(String, "/sensors/thermal/status", latch_qos)
        self.create_subscription(String, "/tether/state", self._on_tether_state, latch_qos)

        self.create_timer(1.0 / max(rate_hz, 0.5), self._tick)

    def _on_tether_state(self, msg: String) -> None:
        self.tether_state = msg.data.strip().upper() or "ATTACHED"

    def _read_zone_temps_c(self) -> dict[str, float]:
        return {"cpu": 42.0, "esc": 39.0, "battery": 35.0}

    def _tick(self) -> None:
        zones = self._read_zone_temps_c()
        max_temp = max(zones.values(), default=0.0)
        self.peak_temp_c = max(self.peak_temp_c, max_temp)

        warn_limit = (
            self._untethered_warn_c
            if self.tether_state == "DETACHED"
            else self._tethered_warn_c
        )

        if max_temp >= self._critical_c:
            status = f"CRITICAL:{max_temp:.1f}C"
        elif max_temp >= warn_limit:
            status = f"WARN:{max_temp:.1f}C"
        else:
            status = f"OK:{max_temp:.1f}C"

        temp_msg = Float32()
        temp_msg.data = float(max_temp)
        self.temp_pub.publish(temp_msg)

        if status != self._last_status:
            self._last_status = status
            status_msg = String()
            status_msg.data = f"{status}|STATE={self.tether_state}|PEAK={self.peak_temp_c:.1f}C"
            self.status_pub.publish(status_msg)
            if status.startswith("CRITICAL"):
                self.get_logger().error(status_msg.data)
            elif status.startswith("WARN"):
                self.get_logger().warning(status_msg.data)


def main() -> None:
    rclpy.init()
    node = ThermalMonitorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
