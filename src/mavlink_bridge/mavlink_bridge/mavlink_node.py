import os
os.environ.setdefault('MAVLINK20', '1')

import rclpy
import math
from rclpy.node import Node
from pymavlink import mavutil
from sensor_msgs.msg import Imu, Range
from geometry_msgs.msg import Vector3Stamped

def euler_to_quaternion(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return qx, qy, qz, qw

class MavlinkNode(Node):
    def __init__(self):
        super().__init__('mavlink_node')
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 115200)
        port = self.get_parameter('port').value
        baudrate = self.get_parameter('baudrate').value
        self.get_logger().info(f'MavlinkNode démarré sur {port} @ {baudrate} bauds')

        #creating 3 publishers (once every start)
        self.imu_pub = self.create_publisher(Imu, '/mavlink/imu', 10)
        self.range_pub = self.create_publisher(Range, '/mavlink/rangefinder', 10)
        self.flow_pub = self.create_publisher(Vector3Stamped, '/mavlink/optical_flow', 10)

        # port is common to linux please check relative port numbre or connexion path (USB0, COM3 or 4 on windows)
        # baudrate is to change dependently on your own device sampling rythm

        self.master = mavutil.mavlink_connection(
            port, 
            baud=baudrate,
            source_system = 255,
            dialect = 'ardupilotmega'
            )

        # sending first heartbeat
        self.master.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,  # Type : ordinateur compagnon (ou MAV_TYPE_GCS)
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0,
            0,
            mavutil.mavlink.MAV_STATE_ACTIVE
        )

        #waiting for flight controller heartbeat so that ardupilot opens TELEM2 flow
        heartbeat = self.master.wait_heartbeat(timeout=5.0)
        
        if heartbeat is None:
            raise TimeoutError("No heartbeat received")

        for msg_id in (30, 132, 100):
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                50000,
                0, 0, 0, 0, 0
            )
        # self.master.mav.request_data_stream_send(
        #     self.master.target_system, 
        #     self.master.target_component,
        #     mavutil.mavlink.MAV_DATA_STREAM_ALL, 
        #     20, #frequency
        #     1 #sending activated, pass to 0 if you desire blocking msg
        # )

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
                    self._publish_imu(msg)
        
                elif msg_type == "DISTANCE_SENSOR":
                    self._publish_range(msg)
        
                elif msg_type == "OPTICAL_FLOW":
                    self._publish_flow(msg)

    #publisher functions called in msg type tests
    def _publish_imu(self, msg):
        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'base_link'

        qx, qy, qz, qw = euler_to_quaternion(msg.roll, msg.pitch, msg.yaw)
        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.orientation.w = qw

        imu_msg.angular_velocity.x = float(msg.rollspeed)
        imu_msg.angular_velocity.y = float(msg.pitchspeed)
        imu_msg.angular_velocity.z = float(msg.yawspeed)

        imu_msg.linear_acceleration_covariance[0] = -1.0
        self.imu_pub.publish(imu_msg)

    def _publish_range(self, msg):
        range_msg = Range()
        range_msg.header.stamp = self.get_clock().now().to_msg()
        range_msg.header.frame_id = 'mtf02p_link'

        # Conversion centimeters -> meters
        range_msg.range = float(msg.current_distance) / 100.0
        range_msg.min_range = float(msg.min_distance) / 100.0
        range_msg.max_range = float(msg.max_distance) / 100.0
        range_msg.radiation_type = Range.INFRARED

        self.range_pub.publish(range_msg)

    def _publish_flow(self, msg):
        flow_msg = Vector3Stamped()
        flow_msg.header.stamp = self.get_clock().now().to_msg()
        flow_msg.header.frame_id = 'mtf02p_link'

        flow_msg.vector.x = float(msg.flow_rate_x)
        flow_msg.vector.y = float(msg.flow_rate_y)
        flow_msg.vector.z = float(msg.quality)

        self.flow_pub.publish(flow_msg)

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