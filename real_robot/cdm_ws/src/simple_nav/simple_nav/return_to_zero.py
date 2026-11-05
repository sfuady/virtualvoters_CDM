
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool


def quat_to_yaw(x, y, z, w):
    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(t3, t4)


def wrap_to_pi(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class ReturnToZeroSimple(Node):
    def __init__(self):
        super().__init__('return_to_zero_simple')

        self.angular_speed = 0.2
        self.tolerance = math.radians(2.0)

        self.current_yaw = 0.0
        self.zero_yaw = None
        self.active = False

        self.create_subscription(
            Imu,
            '/imu',
            self.imu_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Bool,
            '/return_to_zero',
            self.trigger_callback,
            10
        )

        # Publish raw commands as TwistStamped
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel_raw', 10)

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("ReturnToZeroSimple (TwistStamped) started.")

    def imu_callback(self, msg: Imu):
        q = msg.orientation
        self.current_yaw = quat_to_yaw(q.x, q.y, q.z, q.w)

        if self.zero_yaw is None:
            self.zero_yaw = self.current_yaw
            self.get_logger().info(f"Captured zero yaw: {math.degrees(self.zero_yaw):.2f} deg")

    def trigger_callback(self, msg: Bool):
        self.active = msg.data
        if self.active:
            self.get_logger().warn("Returning to zero orientation...")
        else:
            self.stop_robot()

    def stop_robot(self):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        self.cmd_pub.publish(cmd)

    def control_loop(self):
        if not self.active or self.zero_yaw is None:
            return

        error = wrap_to_pi(self.zero_yaw - self.current_yaw)

        if abs(error) < self.tolerance:
            self.get_logger().info("Reached zero orientation.")
            self.stop_robot()
            self.active = False
            return

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()

        cmd.twist.angular.z = self.angular_speed if error > 0 else -self.angular_speed
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ReturnToZeroSimple()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()