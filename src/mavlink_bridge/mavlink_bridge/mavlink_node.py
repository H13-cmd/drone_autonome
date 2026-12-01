import rclpy
from rclpy.node import Node
from pymavlink import mavutil

class MavlinkNode(Node):
    def __init__(self):
        super().__init__('mavlink_node')
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 57600)
        port = self.get_parameter('port').value
        baudrate = self.get_parameter('baudrate').value
        self.get_logger().info(f'MavlinkNode démarré sur {port} @ {baudrate} bauds')

        # port is common to linux please check relative port numbre or connexion path (USB0, COM3 or 4 on windows)
        # baudrate is to change dependently on your own device sampling rythm

        self.master = mavutil.mavlink_connection(port, baud=baudrate)

        # waiting for first heartbeat

        heartbeat = self.master.wait_heartbeat(timeout=5.0)
        if heartbeat is None:
            raise TimeoutError("No heartbeat received")

        self.master.mav.request_data_stream_send(
            self.master.target_system, 
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 
            20, #frequency
            1 #sending activated, pass to 0 is you desire blocking msg
            )

        self.timer = self.create_timer(0.01, self.poll_mavlink)


    def poll_mavlink(self):
        while True:
                msg = self.master.recv_match(blocking=False)
                if msg is None:
                    break #liberates control to rclpy.spin()
        
                msg_type = msg.get_type()
                
                if msg_type == "BAD_DATA": #ignoring "BAD_DATA" messages
                    continue
        
                #testing msg type to print custom info
        
                elif msg_type == "ATTITUDE":
                    self.get_logger().info(
                        f"[ATTITUDE] Roll: {msg.roll:.2f}, Pitch: {msg.pitch:.2f}, Yaw: {msg.yaw:.2f}",
                        throttle_duration_sec=0.5,
                        )
        
                elif msg_type == "DISTANCE_SENSOR":
                    #convert to meters if wanted
                    #dist_m = msg.current_distance / 100.0
                    self.get_logger().info(
                        f"Dist: {msg.current_distance:.2f}",
                        throttle_duration_sec=0.5,
                        )
        
                elif msg_type == "OPTICAL_FLOW_RAD":
                    # integrated_x / y are in radians, integration_time_us in microsecondes
                    dt_s = msg.integration_time_us / 1e6
                    self.get_logger().info(
                        f"[OPTICAL FLOW] X: {msg.integrated_x:.4f} rad, Y: {msg.integrated_y:.4f} rad | "
                        f"dt: {dt_s:.3f} s | Qualité: {msg.quality}/255 | "
                        f"Dist sol: {msg.distance:.2f} m",
                        throttle_duration_sec=0.5,
                    )

def main(args=None):
    rclpy.init(args=args)
    node = MavlinkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.master.close() #closing node before destroying
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()