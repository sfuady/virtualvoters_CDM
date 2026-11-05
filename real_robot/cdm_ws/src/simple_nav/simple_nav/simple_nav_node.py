import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
import sys
import termios
import tty
import math
import select


class SimpleNavigator(Node):
    def __init__(self):
        super().__init__('simple_navigator')

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Subscriber
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        # Timer for safety + publishing (0.5 s)
        self.timer = self.create_timer(0.5, self.control_loop)

        # Desired motion (from keyboard)
        self.desired_linear = 0.0
        self.desired_angular = 0.0

        # Actual motion (after safety)
        self.linear_speed = 0.0
        self.angular_speed = 0.0

        self.linear_step = 0.05
        self.angular_step = 0.2

        # Safety
        self.front_distance = float('inf')
        self.stop_distance = 0.35

        self.get_logger().info(
            'Simple Navigator started\n'
            'Controls:\n'
            '  w/x : increase/decrease forward speed\n'
            '  a/d : rotate left/right\n'
            '  s   : stop\n'
            '  Ctrl+C to quit'
        )

    # ---------- LiDAR ----------
    def scan_callback(self, scan):
        front_distances = []

        for i, r in enumerate(scan.ranges):
            if math.isnan(r) or r <= 0.0:
                continue

            angle = scan.angle_min + i * scan.angle_increment
            if angle >= math.radians(355) or angle <= math.radians(5):
                front_distances.append(r)

        self.front_distance = min(front_distances) if front_distances else float('inf')

    # ---------- TIMER CONTROL LOOP ----------
    def control_loop(self):
        msg = Twist()

        # Safety override
        if self.front_distance < self.stop_distance and self.desired_linear > 0.0:
            self.linear_speed = 0.0
            self.angular_speed = self.desired_angular

            self.get_logger().warn(
                f'Obstacle too close ({self.front_distance:.2f} m) — STOP'
            )
        else:
            self.linear_speed = self.desired_linear
            self.angular_speed = self.desired_angular

        msg.linear.x = self.linear_speed
        msg.angular.z = self.angular_speed
        self.cmd_pub.publish(msg)

        self.get_logger().info(
            f'Cmd | Linear: {self.linear_speed:.2f} m/s | '
            f'Angular: {self.angular_speed:.2f} rad/s | '
            f'Front: {self.front_distance:.2f} m'
        )

    # ---------- KEYBOARD ----------
    def get_key_nonblocking(self):
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            if select.select([sys.stdin], [], [], 0.01)[0]:
                return sys.stdin.read(1)
            return None
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    def run(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

            key = self.get_key_nonblocking()
            if key is None:
                continue

            if key == 'w':
                self.desired_linear += self.linear_step
            elif key == 'x':
                self.desired_linear -= self.linear_step
            elif key == 'a':
                self.desired_angular += self.angular_step
            elif key == 'd':
                self.desired_angular -= self.angular_step
            elif key == 's':
                self.desired_linear = 0.0
                self.desired_angular = 0.0
            elif key == '\x03':
                break



def main():
    rclpy.init()
    node = SimpleNavigator()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
