import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


class TetherLatchNode(Node):
    """Tracks detachable tether state and bridges TF only while ATTACHED."""

    STATES = ("ATTACHED", "RELEASING", "DETACHED", "FAULT")

    def __init__(self) -> None:
        super().__init__("tether_latch_node")
        self.declare_parameter("parent_frame", "tether_release_port")
        self.declare_parameter("child_frame", "surface/tether_seg_7_link")
        self.declare_parameter("release_duration_s", 1.0)
        self.declare_parameter("min_battery_pct", 25.0)
        self.declare_parameter("allow_dock_reattach", True)
        self.declare_parameter("tf_rate_hz", 20.0)

        self.state = "ATTACHED"
        self.battery_pct = 100.0
        self.leak_active = False
        self._release_timer = None

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(String, "/tether/state", latched_qos)
        self.mode_pub = self.create_publisher(String, "/autonomy/mission_mode", latched_qos)

        self.create_subscription(Bool, "/sensors/leak_detected", self.on_leak, 10)
        self.create_subscription(Float32, "/battery/percentage", self.on_battery, 10)

        self.create_service(Trigger, "/tether/release", self.handle_release)
        self.create_service(Trigger, "/tether/arm_dock", self.handle_arm_dock)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.publish_state()

        rate_hz = max(1.0, float(self.get_parameter("tf_rate_hz").value))
        self.create_timer(1.0 / rate_hz, self.tick)

    def on_leak(self, msg: Bool) -> None:
        self.leak_active = bool(msg.data)
        if self.leak_active and self.state == "RELEASING":
            self._cancel_release_timer()
            self.state = "FAULT"
            self.get_logger().error("Leak detected during release; entering FAULT.")
            self.publish_state()

    def on_battery(self, msg: Float32) -> None:
        self.battery_pct = max(0.0, min(100.0, float(msg.data)))

    def _cancel_release_timer(self) -> None:
        if self._release_timer is not None:
            self._release_timer.cancel()
            self.destroy_timer(self._release_timer)
            self._release_timer = None

    def publish_state(self) -> None:
        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)

        mode_msg = String()
        mode_msg.data = "AUTONOMOUS_UNTETHERED" if self.state == "DETACHED" else "TETHERED"
        self.mode_pub.publish(mode_msg)

    def handle_release(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        min_bat = float(self.get_parameter("min_battery_pct").value)

        if self.leak_active:
            res.success = False
            res.message = "Cannot release tether while a leak is active."
            return res
        if self.state == "DETACHED":
            res.success = True
            res.message = "Tether is already DETACHED."
            return res
        if self.state == "RELEASING":
            res.success = False
            res.message = "Release already in progress."
            return res
        if self.battery_pct < min_bat:
            res.success = False
            res.message = (
                f"Battery {self.battery_pct:.1f}% below release threshold {min_bat:.1f}%."
            )
            return res

        self.state = "RELEASING"
        self.publish_state()

        delay = max(0.0, float(self.get_parameter("release_duration_s").value))
        self._cancel_release_timer()
        if delay == 0.0:
            self._complete_release()
        else:
            self._release_timer = self.create_timer(delay, self._complete_release)

        res.success = True
        res.message = f"Tether release started ({delay:.1f}s)."
        return res

    def _complete_release(self) -> None:
        self._cancel_release_timer()
        if self.state == "RELEASING":
            self.state = "DETACHED"
            self.get_logger().warn("Tether DETACHED; switched to AUTONOMOUS_UNTETHERED mode.")
            self.publish_state()

    def handle_arm_dock(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        if not bool(self.get_parameter("allow_dock_reattach").value):
            res.success = False
            res.message = "Re-docking disabled by parameter."
            return res
        if self.state in ("ATTACHED", "RELEASING"):
            res.success = False
            res.message = f"Cannot arm dock from state {self.state}."
            return res
        if self.leak_active:
            res.success = False
            res.message = "Cannot re-dock while a leak is active."
            return res

        self.state = "ATTACHED"
        self.get_logger().info("Tether re-attached / docked.")
        self.publish_state()
        res.success = True
        res.message = "Tether ATTACHED."
        return res

    def tick(self) -> None:
        if self.state != "ATTACHED":
            return

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = str(self.get_parameter("parent_frame").value)
        t.child_frame_id = str(self.get_parameter("child_frame").value)
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)


def main() -> None:
    rclpy.init()
    node = TetherLatchNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()