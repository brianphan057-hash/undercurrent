import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Float64MultiArray


class ThrusterAllocator(Node):
    """Allocates [surge, sway, heave, roll, pitch, yaw] to 6 ducted thrusters."""

    THRUSTER_NAMES = [
        "thruster_port_fwd",
        "thruster_port_mid",
        "thruster_port_aft",
        "thruster_stbd_fwd",
        "thruster_stbd_mid",
        "thruster_stbd_aft",
    ]

    def __init__(self) -> None:
        super().__init__("thruster_allocator")
        # Rows: thrusters; Cols: [fx, fy, fz, mx, my, mz]
        self.mix = np.array([
            [ 0.70,  0.50,  0.0,  0.0,  0.0,  0.65],
            [ 0.00,  0.00,  1.0,  0.5,  0.0,  0.00],
            [ 0.70, -0.50,  0.0,  0.0,  0.0, -0.65],
            [ 0.70, -0.50,  0.0,  0.0,  0.0,  0.65],
            [ 0.00,  0.00,  1.0, -0.5,  0.0,  0.00],
            [ 0.70,  0.50,  0.0,  0.0,  0.0, -0.65],
        ], dtype=float)

        self.sub = self.create_subscription(
            WrenchStamped, "/cmd_wrench", self.on_wrench, 10
        )
        self.pub = self.create_publisher(Float64MultiArray, "/thrusters/cmd", 10)

    def on_wrench(self, msg: WrenchStamped) -> None:
        u = np.array([
            msg.wrench.force.x,
            msg.wrench.force.y,
            msg.wrench.force.z,
            msg.wrench.torque.x,
            msg.wrench.torque.y,
            msg.wrench.torque.z,
        ], dtype=float)
        cmds = np.clip(self.mix @ u, -1.0, 1.0)
        out = Float64MultiArray()
        out.data = cmds.tolist()
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = ThrusterAllocator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()