import os
os.environ.setdefault('MAVLINK20', '1')

import rclpy
import math
from rclpy.node import Node
from pymavlink import mavutil
from sensor_msgs.msg import Imu, Range
from geometry_msgs.msg import Vector3Stamped

import json
import time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Float32
from std_srvs.srv import SetBool, Trigger

COPTER_MODES = {0: 'STABILIZE', 2: 'ALT_HOLD', 4: 'GUIDED', 5: 'LOITER', 6: 'RTL', 9: 'LAND'}
MODE_TO_ID = {name: mode_id for mode_id, name in COPTER_MODES.items()}

def quaternion_to_yaw(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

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

        self.start_time = time.monotonic()
        self.latest_quat = (0.0, 0.0, 0.0, 1.0)
        self.armed = False
        self.custom_mode = -1
        self.mode_name = 'UNKNOWN'
        self.last_heartbeat_time = 0.0

        # Additionnal publishers (EKF3 + flight state)
        self.pose_pub = self.create_publisher(PoseStamped, '/mavlink/local_pose', 10)
        self.state_pub = self.create_publisher(String, '/mavlink/state', 10)

        # Commands from mission_guidance
        self.create_subscription(PoseStamped, '/mavlink/cmd_position', self._cmd_position_cb, 10)
        self.create_subscription(String, '/mavlink/cmd_mode', self._cmd_mode_cb, 10)
        self.create_subscription(Float32, '/mavlink/cmd_takeoff', self._cmd_takeoff_cb, 10)
        self.create_service(SetBool, '/mavlink/arm', self._arm_srv_cb)

        #init calibration calls for PIXHAWK 6C
        self.declare_parameter('auto_level_cal', True)
        self.latest_rpy = (0.0, 0.0, 0.0)
        self.latest_gyro_norm = 999.0
        self.create_service(Trigger, '/mavlink/calibrate_level', self._calibrate_level_srv_cb)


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

        for msg_id in (30, 32, 132, 100):
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                50000,
                0, 0, 0, 0, 0
            )

        self.timer = self.create_timer(0.01, self.poll_mavlink)
        self.hb_timer = self.create_timer(1.0, self._periodic_heartbeat)
        self.startup_cal_timer = self.create_timer(2.5, self._startup_level_cal_cb)


    def poll_mavlink(self):
        while True:
                msg = self.master.recv_match(blocking=False)
                if msg is None:
                    break #liberates control to rclpy.spin()
        
                msg_type = msg.get_type()
                
                if msg_type == "BAD_DATA": #ignoring "BAD_DATA" messages
                    continue

                elif msg_type == "HEARTBEAT":
                    self._handle_heartbeat(msg)

                elif msg_type == "LOCAL_POSITION_NED":
                    self._publish_local_pose(msg)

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
        self.latest_quat = (qx, qy, qz, qw)
        self.latest_rpy = (float(msg.roll), float(msg.pitch), float(msg.yaw))
        self.latest_gyro_norm = math.sqrt(
            msg.rollspeed ** 2 + msg.pitchspeed ** 2 + msg.yawspeed ** 2
        )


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

    def _periodic_heartbeat(self):
        self.master.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0,
            mavutil.mavlink.MAV_STATE_ACTIVE
        )
        state_msg = String()
        state_msg.data = json.dumps({
            'connected': (time.monotonic() - self.last_heartbeat_time) < 3.0,
            'armed': self.armed,
            'mode': self.mode_name,
            'custom_mode': self.custom_mode,
        })
        self.state_pub.publish(state_msg)

    def _handle_heartbeat(self, msg):
        if msg.get_srcSystem() != self.master.target_system:
            return
        if msg.type == mavutil.mavlink.MAV_TYPE_GCS:
            return
        self.last_heartbeat_time = time.monotonic()
        self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        self.custom_mode = int(msg.custom_mode)
        self.mode_name = COPTER_MODES.get(self.custom_mode, f'MODE_{self.custom_mode}')

    def _publish_local_pose(self, msg):
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'odom_ned'
        pose_msg.pose.position.x = float(msg.x)
        pose_msg.pose.position.y = float(msg.y)
        pose_msg.pose.position.z = float(msg.z)
        qx, qy, qz, qw = self.latest_quat
        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw
        self.pose_pub.publish(pose_msg)

    def _cmd_mode_cb(self, msg: String):
        requested = msg.data.strip().upper()
        if requested not in MODE_TO_ID:
            self.get_logger().warn(f'Mode inconnu ignoré : {requested}')
            return
        mode_id = MODE_TO_ID[requested]
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
            0, 0, 0, 0, 0
        )

    def _cmd_position_cb(self, msg: PoseStamped):
        time_boot_ms = int((time.monotonic() - self.start_time) * 1000) & 0xFFFFFFFF
        target_yaw = quaternion_to_yaw(
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w
        )
        # 0x09F8 = contrôle position (x, y, z) + maintien du cap (yaw)
        self.master.mav.set_position_target_local_ned_send(
            time_boot_ms,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0x09F8,
            float(msg.pose.position.x),
            float(msg.pose.position.y),
            float(msg.pose.position.z),
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            float(target_yaw),
            0.0
        )

    def _cmd_takeoff_cb(self, msg: Float32):
        altitude = max(0.3, min(float(msg.data), 3.0))
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0, altitude
        )

    def _arm_srv_cb(self, request, response):
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1.0 if request.data else 0.0, 0, 0, 0, 0, 0, 0
        )
        response.success = True
        response.message = 'OK'
        return response

    # Calibration functions for PIXHAWK 6C
    def _startup_level_cal_cb(self):
        self.startup_cal_timer.cancel()
        if not self.get_parameter('auto_level_cal').value:
            return
        ok, msg = self._trigger_level_calibration()
        if ok:
            self.get_logger().info(f'Calibrage à plat démarrage : {msg}')
        else:
            self.get_logger().warn(f'Calibrage à plat ignoré au démarrage : {msg}')

    def _calibrate_level_srv_cb(self, request, response):
        ok, msg = self._trigger_level_calibration()
        response.success = ok
        response.message = msg
        return response

    def _trigger_level_calibration(self):
        if self.armed:
            return False, 'Drone armé — calibrage interdit'
        if self.latest_gyro_norm > 0.05:
            return False, f'Drone en mouvement (gyro={self.latest_gyro_norm:.3f} rad/s)'

        roll_deg = math.degrees(self.latest_rpy[0])
        pitch_deg = math.degrees(self.latest_rpy[1])
        if abs(roll_deg) > 5.0 or abs(pitch_deg) > 5.0:
            return False, f'Inclinaison trop forte (roll={roll_deg:.1f}°, pitch={pitch_deg:.1f}° > 5°)'

        # MAV_CMD_PREFLIGHT_CALIBRATION : param5 = 2 -> Calibrate Level (horizon)
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            0,
            0, 0, 0, 0,
            2,
            0, 0
        )
        return True, f'OK (assiette initiale roll={roll_deg:.2f}°, pitch={pitch_deg:.2f}°)'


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