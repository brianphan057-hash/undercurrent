import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, String


class FlightControllerBridge(Node):
    """Bridges autopilot telemetry, mission-mode awareness, and leak failsafes."""

    def __init__(self) -> None:
        super().__init__("flight_controller_bridge")
        self.leak_active = False
        self.mission_mode = "TETHERED"
        self.battery_pct = 100.0
        self.last_cmd_time = self.get_clock().now()

        self.create_subscription(Bool, "/sensors/leak_detected", self.on_leak, 10)
        self.create_subscription(String, "/autonomy/mission_mode", self.on_mission_mode, 10)
        self.create_subscription(Float32, "/battery/percentage", self.on_battery, 10)
        self.create_subscription(WrenchStamped, "/autonomy/cmd_wrench", self.on_cmd, 10)

        self.imu_pub = self.create_publisher(Imu, "/imu/data", 20)
        self.depth_pub = self.create_publisher(Float32, "/depth/meters", 20)
        self.safe_wrench_pub = self.create_publisher(WrenchStamped, "/cmd_wrench", 10)

        self.timer = self.create_timer(0.05, self.publish_state)  # 20 Hz

    def on_leak(self, msg: Bool) -> None:
        triggered = bool(msg.data)
        if triggered and not self.leak_active:
            self.get_logger().error("LEAK DETECTED: zeroing thruster wrench.")
        self.leak_active = triggered
        if self.leak_active:
            self.safe_wrench_pub.publish(WrenchStamped())

    def on_mission_mode(self, msg: String) -> None:
        mode = msg.data.strip() or "TETHERED"
        if mode != self.mission_mode:
            self.mission_mode = mode
            self.get_logger().info(f"Mission mode updated: {self.mission_mode}")

    def on_battery(self, msg: Float32) -> None:
        self.battery_pct = max(0.0, min(100.0, float(msg.data)))

    def on_cmd(self, msg: WrenchStamped) -> None:
        self.last_cmd_time = self.get_clock().now()
        if self.leak_active:
            self.safe_wrench_pub.publish(WrenchStamped())
            return
        self.safe_wrench_pub.publish(msg)

    def publish_state(self) -> None:
        now = self.get_clock().now()

        imu = Imu()
        imu.header.stamp = now.to_msg()
        imu.header.frame_id = "base_link"
        imu.orientation.w = 1.0
        self.imu_pub.publish(imu)

        depth = Float32()
        depth.data = 0.0
        self.depth_pub.publish(depth)


def main() -> None:
    rclpy.init()
    node = FlightControllerBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()