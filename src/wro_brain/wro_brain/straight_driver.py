import math
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from tf2_ros import Buffer, TransformListener


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class StraightDriverTF(Node):
    def __init__(self):
        super().__init__('straight_driver')

        self.declare_parameter('target_distance', 1.50)   # metri (<= 0 per andare fino al muro)
        self.declare_parameter('cruise_speed', 0.25)      # m/s
        self.declare_parameter('min_speed', 0.03)         # m/s velocità finale di accostamento
        self.declare_parameter('slowdown_dist', 0.15)     # m inizio decelerazione
        self.declare_parameter('braking_offset', 0.015)   # m anticipo frenata (compensa latenza + inerzia)
        self.declare_parameter('stop_distance', 0.25)     # m sicurezza frontale (/tof/front)
        self.declare_parameter('kp_yaw', 2.2)
        self.declare_parameter('kp_lat', 1.8)
        self.declare_parameter('max_omega', 1.2)

        self.target_distance = float(self.get_parameter('target_distance').value)
        self.cruise_speed = float(self.get_parameter('cruise_speed').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.slowdown_dist = float(self.get_parameter('slowdown_dist').value)
        self.braking_offset = float(self.get_parameter('braking_offset').value)
        self.stop_distance = float(self.get_parameter('stop_distance').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.kp_lat = float(self.get_parameter('kp_lat').value)
        self.max_omega = float(self.get_parameter('max_omega').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tof_sub = self.create_subscription(Range, '/tof/front', self.tof_callback, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.front_distance = float('inf')
        self.start_pose = None
        self.finished = False

        # Ciclo a 50 Hz (20 ms) allineato all'EKF
        self.timer = self.create_timer(0.02, self.control_loop)

    def tof_callback(self, msg: Range):
        if math.isnan(msg.range) or math.isinf(msg.range) or msg.range > msg.max_range:
            self.front_distance = float(msg.max_range)
        elif msg.range < msg.min_range:
            self.front_distance = float(msg.min_range)
        else:
            self.front_distance = float(msg.range)

    def get_map_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.02)
            )
            x = tf.transform.translation.x
            y = tf.transform.translation.y
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return x, y, yaw
        except Exception:
            return None

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        if self.finished:
            self.publish_stop()
            return

        pose = self.get_map_pose()
        if pose is None:
            return

        x, y, yaw = pose

        if self.start_pose is None:
            self.start_pose = (x, y, yaw)
            self.get_logger().info(
                f'Partenza agganciata in map: x={x:.3f} m, y={y:.3f} m, yaw={math.degrees(yaw):.1f}°'
            )
            return

        x0, y0, yaw0 = self.start_pose
        dx = x - x0
        dy = y - y0

        along_dist = dx * math.cos(yaw0) + dy * math.sin(yaw0)
        cross_track_err = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
        yaw_err = normalize_angle(yaw0 - yaw)

        # 1. Arresto sicurezza ToF frontale
        if self.front_distance <= (self.stop_distance + self.braking_offset):
            self.publish_stop()
            self.finished = True
            self.get_logger().info(
                f'ARRESTO SICUREZZA ToF: ostacolo a {self.front_distance:.3f} m (percorsi {along_dist:.3f} m).'
            )
            return

        # 2. Arresto al target compensato con braking_offset
        effective_target = max(0.0, self.target_distance - self.braking_offset)
        if self.target_distance > 0.0 and along_dist >= effective_target:
            self.publish_stop()
            self.finished = True
            self.get_logger().info(
                f'COMANDO STOP INVIATO a {along_dist:.3f} m (target={self.target_distance:.3f} m, '
                f'err_lat={cross_track_err*100:.1f} cm).'
            )
            return

        # 3. Profilo di velocità lineare con decelerazione dolce
        dist_limits = [self.front_distance - self.stop_distance]
        if self.target_distance > 0.0:
            dist_limits.append(self.target_distance - along_dist)
        remaining = max(0.0, min(dist_limits))

        if remaining < self.slowdown_dist:
            ratio = remaining / self.slowdown_dist
            vx = self.min_speed + (self.cruise_speed - self.min_speed) * ratio
        else:
            vx = self.cruise_speed

        # 4. Controllo angolare + correzione deriva laterale
        omega = (self.kp_yaw * yaw_err) - (self.kp_lat * cross_track_err)
        omega = max(-self.max_omega, min(self.max_omega, omega))

        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.angular.z = float(omega)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = StraightDriverTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()