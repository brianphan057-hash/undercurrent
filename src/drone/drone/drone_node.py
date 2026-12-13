import rclpy
from rclpy.node import Node

def main(args=None):
    rclpy.init(args=args)

    node = Node('drone_node')

    node.get_logger().info('hey!')

    rclpy.shutdown()
if __name__ == '__main__':
    main()