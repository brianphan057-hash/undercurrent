import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, String
# publishes current temp, battery, etc for other nodes to subscribe to

class SensorsNode(Node):
    """Publishes leak and battery telemetry with tether-aware filtering."""

    def __init__(self) -> None:
        super().__init__("sensors")
        self.declare_parameter("poll_rate_hz", 2.0)
        self.declare_parameter("tethered_sag_allowance_pct", 2.0)
        self.declare_parameter("untethered_sag_allowance_pct", 5.0)

        rate_hz = float(self.get_parameter("poll_rate_hz").value)
        self._tethered_sag = float(self.get_parameter("tethered_sag_allowance_pct").value)
        self._untethered_sag = float(self.get_parameter("untethered_sag_allowance_pct").value)

        self.tether_state = "ATTACHED"
        self._filtered_battery_pct = 100.0

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.leak_pub = self.create_publisher(Bool, "/sensors/leak_detected", 10)
        self.battery_pub = self.create_publisher(Float32, "/battery/percentage", 10)
        self.create_subscription(String, "/tether/state", self._on_tether_state, latch_qos)

        self.create_timer(1.0 / max(rate_hz, 0.5), self._publish_sensors)

    def _on_tether_state(self, msg: String) -> None:
        self.tether_state = msg.data.strip().upper() or "ATTACHED"

    def _read_hardware(self) -> tuple[bool, float]:
        return False, 100.0

    def _publish_sensors(self) -> None:
        leak_detected, raw_battery_pct = self._read_hardware()
        sag_allowance = (
            self._untethered_sag
            if self.tether_state == "DETACHED"
            else self._tethered_sag
        )
        adjusted_pct = max(0.0, min(100.0, raw_battery_pct + sag_allowance))
        self._filtered_battery_pct = 0.8 * self._filtered_battery_pct + 0.2 * adjusted_pct

        leak_msg = Bool()
        leak_msg.data = bool(leak_detected)
        self.leak_pub.publish(leak_msg)

        batt_msg = Float32()
        batt_msg.data = float(self._filtered_battery_pct)
        self.battery_pub.publish(batt_msg)


def main() -> None:
    rclpy.init()
    node = SensorsNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
