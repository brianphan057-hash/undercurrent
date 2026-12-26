import math
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32, String


class AutonomyNode(Node):
    def __init__(self) -> None:
        super().__init__("autonomy_node")
        self.declare_parameter("soft_temp_c", 60.0)
        self.declare_parameter("detached_return_battery_pct", 30.0)
        self.declare_parameter("obstacle_stop_m", 1.5)

        self._soft_temp_c = float(self.get_parameter("soft_temp_c").value)
        self._return_batt_pct = float(self.get_parameter("detached_return_battery_pct").value)
        self._obstacle_stop_m = float(self.get_parameter("obstacle_stop_m").value)

        self.tether_state = "ATTACHED"
        self.leak_active = False
        self.battery_pct = 100.0
        self.temp_c = 0.0
        self.sonar_range_m = math.inf
        self.camera_status = "NO_FRAME"

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.wrench_pub = self.create_publisher(WrenchStamped, "/autonomy/cmd_wrench", 10)
        self.mode_pub = self.create_publisher(String, "/autonomy/mission_mode", 10)

        self.create_subscription(String, "/tether/state", self._on_tether, latch_qos)
        self.create_subscription(Bool, "/sensors/leak_detected", self._on_leak, 10)
        self.create_subscription(Float32, "/battery/percentage", self._on_battery, 10)
        self.create_subscription(Float32, "/sensors/temperature_c", self._on_temp, 10)
        self.create_subscription(Range, "/sensors/sonar/range_m", self._on_sonar, 10)
        self.create_subscription(String, "/sensors/camera/status", self._on_camera_status, latch_qos)

        self.create_timer(0.05, self._tick)

    def _on_tether(self, msg: String) -> None:
        self.tether_state = msg.data.strip().upper() or "ATTACHED"

    def _on_leak(self, msg: Bool) -> None:
        self.leak_active = bool(msg.data)

    def _on_battery(self, msg: Float32) -> None:
        self.battery_pct = float(msg.data)

    def _on_temp(self, msg: Float32) -> None:
        self.temp_c = float(msg.data)

    def _on_sonar(self, msg: Range) -> None:
        self.sonar_range_m = float(msg.range) if math.isfinite(msg.range) else math.inf

    def _on_camera_status(self, msg: String) -> None:
        self.camera_status = msg.data.strip().upper()

    def _tick(self) -> None:
        wrench = WrenchStamped()
        wrench.header.stamp = self.get_clock().now().to_msg()
        wrench.header.frame_id = "base_link"

        if self.leak_active:
            mode = "ABORT"
        elif self.tether_state == "DETACHED":
            if self.battery_pct <= self._return_batt_pct or self.temp_c >= self._soft_temp_c:
                mode = "RETURN_DOCK"
                wrench.wrench.force.x = -1.5
            elif self.sonar_range_m < self._obstacle_stop_m:
                mode = "STATION_KEEP"
            else:
                mode = "UNTETHERED"
                wrench.wrench.force.x = 1.0
        elif self.tether_state == "DOCKING":
            mode = "DOCKING"
            wrench.wrench.force.x = -0.5 if self.sonar_range_m >= self._obstacle_stop_m else 0.0
        else:
            mode = "TETHERED"

        mode_msg = String()
        mode_msg.data = mode
        self.mode_pub.publish(mode_msg)
        self.wrench_pub.publish(wrench)


def main() -> None:
    rclpy.init()
    node = AutonomyNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()