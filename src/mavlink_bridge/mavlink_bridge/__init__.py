import rclpy
from rclpy.node import Node


class MavlinkBridgeNode(Node):
def __init__(self) -> None:
    super().__init__("mavlink_bridge")
    self.declare_parameter("port", "/dev/ttyAMA0")
    self.declare_parameter("baudrate", 115200)
    port = self.get_parameter("port").get_parameter_value().string_value
    baud = self.get_parameter("baudrate").get_parameter_value().integer_value
    self.get_logger().info(f"Initialisé sur {port} @ {baud} bauds")


def main(args=None) -> None:
rclpy.init(args=args)
node = MavlinkBridgeNode()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.shutdown()