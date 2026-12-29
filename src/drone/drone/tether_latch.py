import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger


class TetherLatch(Node):
    """State authority for /tether/state (ATTACHED vs DETACHED vs DOCKING)."""

    def __init__(self) -> None:
        super().__init__("tether_latch")
        self.declare_parameter("detachable_tether", True)
        self.declare_parameter("initial_tether_state", "ATTACHED")
        self._detachable = bool(self.get_parameter("detachable_tether").value)
        initial_state = str(self.get_parameter("initial_tether_state").value).strip().upper()

        self.state = initial_state if initial_state in {"ATTACHED", "DETACHED", "DOCKING"} else "ATTACHED"
        self.leak_active = False
        self.battery_pct = 100.0

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(String, "/tether/state", latch_qos)

        self.create_subscription(Bool, "/sensors/leak_detected", self._on_leak, 10)
        self.create_subscription(Float32, "/battery/percentage", self._on_battery, 10)

        self.create_service(Trigger, "/tether/release", self._on_release)
        self.create_service(Trigger, "/tether/arm_dock", self._on_arm_dock)
        self._publish_state()

    def _publish_state(self) -> None:
        msg = String()
        msg.data = self.state
        self.state_pub.publish(msg)

    def _on_leak(self, msg: Bool) -> None:
        self.leak_active = bool(msg.data)

    def _on_battery(self, msg: Float32) -> None:
        self.battery_pct = float(msg.data)

    def _on_release(self, request, response):
        if not self._detachable:
            response.success = False
            response.message = "Refused: detachable_tether is disabled."
            return response
        if self.leak_active:
            response.success = False
            response.message = "Refused: leak detected."
            return response
        if self.battery_pct < 35.0:
            response.success = False
            response.message = "Refused: insufficient battery for untethered mission."
            return response
        if self.state != "ATTACHED":
            response.success = False
            response.message = f"Refused: cannot release from {self.state}."
            return response

        self.state = "DETACHED"
        self._publish_state()
        response.success = True
        response.message = "Tether released; vehicle is DETACHED."
        return response

    def _on_arm_dock(self, request, response):
        if self.state == "DETACHED":
            self.state = "DOCKING"
            self._publish_state()
            response.success = True
            response.message = "Docking armed."
        else:
            response.success = False
            response.message = f"Cannot arm dock from {self.state}."
        return response


def main() -> None:
    rclpy.init()
    node = TetherLatch()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
