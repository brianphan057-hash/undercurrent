import rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from std_msgs.msg import Bool


class ThermalPowerMonitor(Node):
    def __init__(self) -> None:
        super().__init__("thermal_power_monitor")
        self.declare_parameter("temp_throttle_c", 75.0)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics/compute", 10)
        self.shed_pub = self.create_publisher(Bool, "/autonomy/shed_ai_load", 10)
        self.timer = self.create_timer(1.0, self.tick)

    def _read_cpu_temp_c(self) -> float:
        try:
            with open("/sys/class/thermal/thermal_zone0/temp", "r", encoding="utf-8") as f:
                return int(f.read().strip()) / 1000.0
        except OSError:
            return 42.0

    def tick(self) -> None:
        temp_c = self._read_cpu_temp_c()
        limit_c = float(self.get_parameter("temp_throttle_c").value)
        shed = temp_c >= limit_c

        shed_msg = Bool()
        shed_msg.data = shed
        self.shed_pub.publish(shed_msg)

        status = DiagnosticStatus()
        status.name = "BOM_17_21_AutonomyStack"
        status.level = DiagnosticStatus.WARN if shed else DiagnosticStatus.OK
        status.message = "AI load shed due to thermal limit" if shed else "Nominal"
        status.values = [KeyValue(key="temp_c", value=f"{temp_c:.1f}")]

        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [status]
        self.diag_pub.publish(arr)


def main() -> None:
    rclpy.init()
    node = ThermalPowerMonitor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()