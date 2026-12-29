import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, Float64MultiArray, String


class Thrusters(Node):
    """Allocates 6-DOF /cmd_wrench to the LIFELINE 6-thruster layout:
    [0] front_left_horiz  (vectored)
    [1] front_right_horiz (vectored)
    [2] rear_left_horiz   (vectored)
    [3] rear_right_horiz  (vectored)
    [4] mid_left_vert     (vertical)
    [5] mid_right_vert    (vertical)
    """

    def __init__(self) -> None:
        super().__init__("thrusters")
        self.declare_parameter("tethered_max_n", 40.0)
        self.declare_parameter("untethered_max_n", 25.0)
        self.declare_parameter("half_width_m", 0.3225)  # 645 mm / 2[cite: 1, 2]

        self._tethered_max_n = float(self.get_parameter("tethered_max_n").value)
        self._untethered_max_n = float(self.get_parameter("untethered_max_n").value)
        self._r_arm = float(self.get_parameter("half_width_m").value)

        self.tether_state = "ATTACHED"
        self.temp_c = 0.0

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.cmd_pub = self.create_publisher(Float64MultiArray, "/thrusters/cmd", 10)
        self.create_subscription(String, "/tether/state", self._on_tether, latch_qos)
        self.create_subscription(Float32, "/sensors/temperature_c", self._on_temp, 10)
        self.create_subscription(WrenchStamped, "/cmd_wrench", self._on_wrench, 10)

    def _on_tether(self, msg: String) -> None:
        self.tether_state = msg.data.strip().upper() or "ATTACHED"

    def _on_temp(self, msg: Float32) -> None:
        self.temp_c = float(msg.data)

    @staticmethod
    def _clamp(val: float, limit: float) -> float:
        return max(-limit, min(limit, val))

    def _on_wrench(self, msg: WrenchStamped) -> None:
        limit = (
            self._tethered_max_n
            if self.tether_state == "ATTACHED"
            else self._untethered_max_n
        )
        if self.temp_c >= 65.0:
            limit *= 0.6

        fx = float(msg.wrench.force.x)
        fy = float(msg.wrench.force.y)
        fz = float(msg.wrench.force.z)
        tx = float(msg.wrench.torque.x)
        tz = float(msg.wrench.torque.z)

        yaw_term = tz / max(self._r_arm, 1e-3) * 0.25
        fl = 0.25 * fx - 0.25 * fy + yaw_term
        fr = 0.25 * fx + 0.25 * fy - yaw_term
        rl = 0.25 * fx + 0.25 * fy + yaw_term
        rr = 0.25 * fx - 0.25 * fy - yaw_term

        roll_term = tx / max(self._r_arm, 1e-3) * 0.5
        vl = 0.5 * fz + roll_term
        vr = 0.5 * fz - roll_term

        out = Float64MultiArray()
        out.data = [
            self._clamp(fl, limit),
            self._clamp(fr, limit),
            self._clamp(rl, limit),
            self._clamp(rr, limit),
            self._clamp(vl, limit),
            self._clamp(vr, limit),
        ]
        self.cmd_pub.publish(out)


def main() -> None:
    rclpy.init()
    node = Thrusters()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
