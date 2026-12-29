import math
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, String


class FlightControllerBridge(Node):
    """Central gate for /autonomy/cmd_wrench with tethered/untethered timeouts."""

    ACTIVE_MODES = {
        "TETHERED",
        "UNTETHERED",
        "AUTONOMOUS",
        "STATION_KEEP",
        "TRANSIT",
        "DOCKING",
        "RETURN_DOCK",
        "SURFACING",
    }

    def __init__(self) -> None:
        super().__init__("flight_controller_bridge")
        self.declare_parameter("tethered_timeout_sec", 0.5)
        self.declare_parameter("untethered_timeout_sec", 0.25)
        self.declare_parameter("min_battery_pct", 15.0)
        self.declare_parameter("max_temp_c", 75.0)

        self._tethered_timeout_sec = float(self.get_parameter("tethered_timeout_sec").value)
        self._untethered_timeout_sec = float(self.get_parameter("untethered_timeout_sec").value)
        self._min_battery_pct = float(self.get_parameter("min_battery_pct").value)
        self._max_temp_c = float(self.get_parameter("max_temp_c").value)

        self.leak_active = False
        self.thermal_fault = False
        self.mission_mode = "TETHERED"
        self.tether_state = "ATTACHED"
        self.battery_pct = 100.0
        self.last_wrench = WrenchStamped()
        self.last_cmd_time: Time | None = None
        self._timeout_logged = False

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(Bool, "/sensors/leak_detected", self.on_leak, 10)
        self.create_subscription(Float32, "/sensors/temperature_c", self.on_temperature, 10)
        self.create_subscription(String, "/autonomy/mission_mode", self.on_mission_mode, 10)
        self.create_subscription(String, "/tether/state", self.on_tether_state, latch_qos)
        self.create_subscription(Float32, "/battery/percentage", self.on_battery, 10)
        self.create_subscription(WrenchStamped, "/autonomy/cmd_wrench", self.on_cmd, 10)

        self.imu_pub = self.create_publisher(Imu, "/imu/data", 20)
        self.depth_pub = self.create_publisher(Float32, "/depth/meters", 20)
        self.safe_wrench_pub = self.create_publisher(WrenchStamped, "/cmd_wrench", 10)

        self.timer = self.create_timer(0.05, self.publish_state)

    def _is_untethered(self) -> bool:
        return (
            self.tether_state in {"DETACHED", "RELEASED", "UNTETHERED"}
            or self.mission_mode == "UNTETHERED"
        )

    def _active_timeout_sec(self) -> float:
        return self._untethered_timeout_sec if self._is_untethered() else self._tethered_timeout_sec

    @staticmethod
    def _zero_wrench(stamp, frame_id: str = "base_link") -> WrenchStamped:
        msg = WrenchStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        return msg

    @staticmethod
    def _sanitize_wrench(msg: WrenchStamped, stamp) -> WrenchStamped:
        vals = [
            msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z,
            msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z,
        ]
        if any(math.isnan(v) or math.isinf(v) for v in vals):
            return FlightControllerBridge._zero_wrench(stamp)
        out = WrenchStamped()
        out.header.stamp = stamp
        out.header.frame_id = msg.header.frame_id or "base_link"
        out.wrench = msg.wrench
        return out

    def on_leak(self, msg: Bool) -> None:
        triggered = bool(msg.data)
        if triggered and not self.leak_active:
            self.get_logger().error("LEAK DETECTED: zeroing thruster wrench.")
        self.leak_active = triggered

    def on_temperature(self, msg: Float32) -> None:
        temp_c = float(msg.data)
        if temp_c >= self._max_temp_c and not self.thermal_fault:
            self.thermal_fault = True
            self.get_logger().error(f"THERMAL LIMIT ({temp_c:.1f} C): zeroing thruster wrench.")

    def on_mission_mode(self, msg: String) -> None:
        mode = msg.data.strip().upper() or "TETHERED"
        if mode != self.mission_mode:
            self.mission_mode = mode
            self.get_logger().info(f"Mission mode updated: {self.mission_mode}")

    def on_tether_state(self, msg: String) -> None:
        state = msg.data.strip().upper() or "ATTACHED"
        if state != self.tether_state:
            self.tether_state = state
            self.get_logger().info(f"Tether state updated: {self.tether_state}")

    def on_battery(self, msg: Float32) -> None:
        self.battery_pct = max(0.0, min(100.0, float(msg.data)))

    def on_cmd(self, msg: WrenchStamped) -> None:
        self.last_wrench = msg
        self.last_cmd_time = self.get_clock().now()
        self._timeout_logged = False

    def publish_state(self) -> None:
        now = self.get_clock().now()
        stamp = now.to_msg()

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = "base_link"
        imu.orientation.w = 1.0
        self.imu_pub.publish(imu)

        depth = Float32()
        depth.data = 0.0
        self.depth_pub.publish(depth)

        timeout_sec = self._active_timeout_sec()
        stale = (
            self.last_cmd_time is None
            or (now - self.last_cmd_time).nanoseconds / 1e9 > timeout_sec
        )
        low_battery = self.battery_pct <= self._min_battery_pct
        mode_allowed = self.mission_mode in self.ACTIVE_MODES

        if self.leak_active or self.thermal_fault or low_battery or not mode_allowed:
            cmd = self._zero_wrench(stamp)
        elif stale:
            cmd = self._zero_wrench(stamp)
            if not self._timeout_logged:
                self.get_logger().warning(
                    f"No /autonomy/cmd_wrench for {timeout_sec:.2f}s ({self.tether_state}/{self.mission_mode}); zeroing."
                )
                self._timeout_logged = True
        else:
            cmd = self._sanitize_wrench(self.last_wrench, stamp)

        self.safe_wrench_pub.publish(cmd)


def main() -> None:
    rclpy.init()
    node = FlightControllerBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
