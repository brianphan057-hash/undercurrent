import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool


class VisionPerceptionNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_perception_node")
        self.declare_parameter("min_clearance_m", 0.8)

        self.create_subscription(Image, "/camera/front_dome/image_raw", self.on_image, 5)
        self.create_subscription(LaserScan, "/sonar/scan", self.on_scan, 10)
        self.obstacle_pub = self.create_publisher(Bool, "/autonomy/obstacle_close", 10)

    def on_image(self, _msg: Image) -> None:
        # Hook TensorRT / ONNX Runtime inference here on BOM 19.
        pass

    def on_scan(self, msg: LaserScan) -> None:
        thresh = float(self.get_parameter("min_clearance_m").value)
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        close = bool(valid and min(valid) < thresh)

        out = Bool()
        out.data = close
        self.obstacle_pub.publish(out)


def main() -> None:
    rclpy.init()
    node = VisionPerceptionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()