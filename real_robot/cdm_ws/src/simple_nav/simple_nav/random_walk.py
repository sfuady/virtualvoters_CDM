import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
import time
import random


class RandomWalk(Node):
    def __init__(self):
        super().__init__('random_walk')

        self.declare_parameter("robot_id", 6)
        self.robot_id = int(self.get_parameter("robot_id").value)

        # Publish raw commands as TwistStamped
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel_raw', 10)

        self.forward_speed = 0.1

        base_turn_speed = 0.3
        self.turn_speed = abs(base_turn_speed) if (self.robot_id % 2 == 0) else -abs(base_turn_speed)

        self.forward_mean = 5.0
        self.turn_min = 0.0
        self.turn_max = 5.0

        self.state = 'FORWARD'
        self.state_start_time = time.monotonic()

        self.current_forward_time = self.sample_forward_time()
        self.current_turn_time = self.sample_turn_time()

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('Random walk (TwistStamped) node started')

    def sample_forward_time(self):
        t = random.expovariate(1.0 / self.forward_mean)
        self.get_logger().info(f'[RANDOM] Forward time sampled: {t:.2f} s (exp, mean={self.forward_mean})')
        return t

    def sample_turn_time(self):
        t = random.uniform(self.turn_min, self.turn_max)
        self.get_logger().info(f'[RANDOM] Turn time sampled: {t:.2f} s (uniform {self.turn_min}-{self.turn_max})')
        return t

    def control_loop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        # msg.header.frame_id = "base_link"  # usually not required for cmd_vel

        elapsed = time.monotonic() - self.state_start_time

        if self.state == 'FORWARD':
            msg.twist.linear.x = self.forward_speed

            if elapsed >= self.current_forward_time:
                self.state = 'TURN'
                self.state_start_time = time.monotonic()
                self.current_turn_time = self.sample_turn_time()
                self.get_logger().info('STATE → TURN')

        elif self.state == 'TURN':
            msg.twist.angular.z = self.turn_speed

            if elapsed >= self.current_turn_time:
                self.state = 'FORWARD'
                self.state_start_time = time.monotonic()
                self.current_forward_time = self.sample_forward_time()
                self.get_logger().info('STATE → FORWARD')

        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RandomWalk()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()