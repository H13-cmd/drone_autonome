import rclpy
from rclpy.node import Node

class MavlinkNode(Node):
    def __init__(self):
        super().__init__('mavlink_node')
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 57600)
        port = self.get_parameter('port').value
        baudrate = self.get_parameter('baudrate').value
        self.get_logger().info(f'MavlinkNode démarré sur {port} @ {baudrate} bauds')
    
def main(args=None):
    rclpy.init(args=args)
    node = MavlinkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()