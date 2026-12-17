import json
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Range
from std_msgs.msg import String, Float32
from std_srvs.srv import SetBool


def quaternion_to_yaw(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def yaw_to_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class GuidanceNode(Node):
    def __init__(self):
        super().__init__('guidance_node')

        self.declare_parameter('auto_takeoff', True)
        self.declare_parameter('target_distance', 4.0)
        self.declare_parameter('takeoff_altitude', 1.0)
        self.declare_parameter('pos_tolerance', 0.15)
        self.declare_parameter('max_move_time', 20.0)

        self.auto_takeoff = bool(self.get_parameter('auto_takeoff').value)
        self.target_distance = float(self.get_parameter('target_distance').value)
        self.takeoff_altitude = float(self.get_parameter('takeoff_altitude').value)
        self.pos_tolerance = float(self.get_parameter('pos_tolerance').value)
        self.max_move_time = float(self.get_parameter('max_move_time').value)

        # État capteurs et Pixhawk
        self.connected = False
        self.armed = False
        self.mode = 'UNKNOWN'
        self.pose = None
        self.pose_time = 0.0
        self.range_m = None
        self.range_time = 0.0

        # Variables de mission
        self.state = 'WAIT_READY'
        self.state_enter_time = time.monotonic()
        self.last_cmd_time = 0.0
        self.arm_future = None
        self.takeoff_sent = False
        self.target_pose = None

        # Subscribers vers mavlink_bridge
        self.create_subscription(String, '/mavlink/state', self._state_cb, 10)
        self.create_subscription(PoseStamped, '/mavlink/local_pose', self._pose_cb, 10)
        self.create_subscription(Range, '/mavlink/rangefinder', self._range_cb, 10)

        # Publishers & service vers mavlink_bridge
        self.mode_pub = self.create_publisher(String, '/mavlink/cmd_mode', 10)
        self.pos_pub = self.create_publisher(PoseStamped, '/mavlink/cmd_position', 10)
        self.takeoff_pub = self.create_publisher(Float32, '/mavlink/cmd_takeoff', 10)
        self.arm_client = self.create_client(SetBool, '/mavlink/arm')

        # Boucle de guidage à 10 Hz
        self.timer = self.create_timer(0.1, self._control_loop)
        self.get_logger().info(
            f'GuidanceNode prêt (10 Hz | auto_takeoff={self.auto_takeoff} | distance={self.target_distance} m)'
        )

    def _state_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.connected = bool(data.get('connected', False))
            self.armed = bool(data.get('armed', False))
            self.mode = str(data.get('mode', 'UNKNOWN'))
        except json.JSONDecodeError:
            pass

    def _pose_cb(self, msg: PoseStamped):
        self.pose = msg
        self.pose_time = time.monotonic()

    def _range_cb(self, msg: Range):
        self.range_m = float(msg.range)
        self.range_time = time.monotonic()

    def _transition(self, new_state: str):
        if self.state != new_state:
            self.get_logger().info(f'Mission State : {self.state} -> {new_state}')
            self.state = new_state
            self.state_enter_time = time.monotonic()

    def _sensors_fresh(self) -> bool:
        now = time.monotonic()
        return (
            self.connected
            and self.pose is not None
            and (now - self.pose_time) < 1.0
            and self.range_m is not None
            and (now - self.range_time) < 1.0
        )

    def _send_mode(self, mode_name: str):
        now = time.monotonic()
        if (now - self.last_cmd_time) >= 1.0:
            msg = String()
            msg.data = mode_name
            self.mode_pub.publish(msg)
            self.last_cmd_time = now

    def _build_target_pose(self) -> PoseStamped:
        x0 = self.pose.pose.position.x
        y0 = self.pose.pose.position.y
        z0 = self.pose.pose.position.z
        q = self.pose.pose.orientation
        yaw0 = quaternion_to_yaw(q.x, q.y, q.z, q.w)

        target = PoseStamped()
        target.header.frame_id = 'odom_ned'
        target.pose.position.x = x0 + self.target_distance * math.cos(yaw0)
        target.pose.position.y = y0 + self.target_distance * math.sin(yaw0)
        target.pose.position.z = z0

        qx, qy, qz, qw = yaw_to_quaternion(yaw0)
        target.pose.orientation.x = qx
        target.pose.orientation.y = qy
        target.pose.orientation.z = qz
        target.pose.orientation.w = qw

        self.get_logger().info(
            f'Target calculated : ({x0:.2f}, {y0:.2f}) -> '
            f'({target.pose.position.x:.2f}, {target.pose.position.y:.2f}), '
            f'z={z0:.2f} m, cap={math.degrees(yaw0):.1f}°'
        )
        return target

    def _control_loop(self):
        now = time.monotonic()

        # Sécurité vol réel : si le pilote quitte GUIDED à la radio, on rend la main
        if not self.auto_takeoff and self.state in ('STABILIZE_HOVER', 'MOVE_FORWARD_4M', 'HOLD'):
            if self.mode != 'GUIDED':
                self.get_logger().warn(f'Mode switched to {self.mode} — Guidance stopped, back to WAIT_READY')
                self.target_pose = None
                self._transition('WAIT_READY')
                return

        if self.state == 'WAIT_READY':
            if not self._sensors_fresh():
                return
            if self.auto_takeoff:
                self._transition('SET_GUIDED')
            elif self.armed and self.mode == 'GUIDED' and self.range_m >= 0.5:
                self._transition('STABILIZE_HOVER')

        elif self.state == 'SET_GUIDED':
            if self.mode == 'GUIDED':
                self._transition('ARM')
            else:
                self._send_mode('GUIDED')

        elif self.state == 'ARM':
            if self.armed:
                self.takeoff_sent = False
                self._transition('TAKEOFF')
            elif (now - self.last_cmd_time) >= 1.5 and self.arm_client.service_is_ready():
                req = SetBool.Request()
                req.data = True
                self.arm_future = self.arm_client.call_async(req)
                self.last_cmd_time = now
                self.get_logger().info('Demande d\'armement envoyée...')

        elif self.state == 'TAKEOFF':
            if not self.takeoff_sent:
                msg = Float32()
                msg.data = self.takeoff_altitude
                self.takeoff_pub.publish(msg)
                self.takeoff_sent = True
            elif self.range_m is not None and self.range_m >= (0.85 * self.takeoff_altitude):
                self._transition('STABILIZE_HOVER')

        elif self.state == 'STABILIZE_HOVER':
            if (now - self.state_enter_time) >= 2.0 and self.pose is not None:
                self.target_pose = self._build_target_pose()
                self._transition('MOVE_FORWARD_4M')

        elif self.state == 'MOVE_FORWARD_4M':
            if self.target_pose is None or self.pose is None:
                return

            self.target_pose.header.stamp = self.get_clock().now().to_msg()
            self.pos_pub.publish(self.target_pose)

            dx = self.target_pose.pose.position.x - self.pose.pose.position.x
            dy = self.target_pose.pose.position.y - self.pose.pose.position.y
            dist_remaining = math.hypot(dx, dy)

            if dist_remaining <= self.pos_tolerance:
                self.get_logger().info(f'Cible 4 m atteinte (erreur = {dist_remaining:.2f} m)')
                self._transition('HOLD')
            elif (now - self.state_enter_time) >= self.max_move_time:
                self.get_logger().warn(f'Timeout {self.max_move_time} s — maintien sur place (reste {dist_remaining:.2f} m)')
                self._transition('HOLD')

        elif self.state == 'HOLD':
            if self.target_pose is not None:
                self.target_pose.header.stamp = self.get_clock().now().to_msg()
                self.pos_pub.publish(self.target_pose)


def main(args=None):
    rclpy.init(args=args)
    node = GuidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()