import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, Range


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class StraightDriver(Node):
    def __init__(self):
        super().__init__('straight_driver')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.imu_sub = self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.front_tof_sub = self.create_subscription(Range, '/tof/front', self.tof_callback, 10)

        self.current_yaw = None
        self.target_yaw = None
        self.front_distance = 4.0

        # Parametri regolabili
        self.forward_speed = 0.25  # m/s
        self.kp_yaw = 2.5          # guadagno proporzionale sterzata
        self.stop_distance = 0.25  # ferma a 25 cm dall'ostacolo frontale

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

    def imu_callback(self, msg: Imu):
        self.current_yaw = yaw_from_quaternion(msg.orientation)
        if self.target_yaw is None:
            self.target_yaw = self.current_yaw
            self.get_logger().info(f'Rotta agganciata a {math.degrees(self.target_yaw):.1f}°')

    def tof_callback(self, msg: Range):
        if msg.min_range <= msg.range <= msg.max_range:
            self.front_distance = msg.range

    def control_loop(self):
        if self.current_yaw is None:
            return

        cmd = Twist()

        # Arresto di sicurezza se c'è un muro/ostacolo davanti
        if self.front_distance <= self.stop_distance:
            self.cmd_pub.publish(cmd)  # velocità 0.0
            return

        # Correzione continua per mantenere la rotta rettilinea
        yaw_error = normalize_angle(self.target_yaw - self.current_yaw)
        angular_correction = self.kp_yaw * yaw_error

        # Limita la correzione massima a ±1.0 rad/s
        cmd.linear.x = self.forward_speed
        cmd.angular.z = max(-1.0, min(1.0, angular_correction))
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = StraightDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())  # stop sicuro all'uscita
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()