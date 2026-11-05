import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
import math


class SimpleNavSafety(Node):
    def __init__(self):
        super().__init__('simple_nav_safety')

        self.declare_parameter("robot_id", 6)
        self.robot_id = int(self.get_parameter("robot_id").value)

        # Subscribe to raw velocity commands (TwistStamped)
        self.cmd_sub = self.create_subscription(
            TwistStamped,
            '/cmd_vel_raw',
            self.cmd_callback,
            10
        )

        # Subscribe to LiDAR
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        # Subscribe to remote stop messages
        self.msg_sub = self.create_subscription(
            String,
            '/msg_received',
            self.msg_callback,
            10
        )

        # Publish safe velocity commands (TwistStamped)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel_safe', 10)

        self.remote_stop = False
        self.latest_cmd = TwistStamped()

        self.front_distance = float('inf')
        self.stop_distance = 0.35

        # Turn direction based on robot_id
        base_turn_speed = 0.2
        self.turn_speed = abs(base_turn_speed) if (self.robot_id % 2 == 0) else -abs(base_turn_speed)

        # Safety loop (10 Hz)
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('Simple Nav Safety (TwistStamped) node started')

    def cmd_callback(self, msg: TwistStamped):
        self.latest_cmd = msg

    def msg_callback(self, msg: String):
        text = msg.data.strip().upper()
        if text == "OUT":
            self.remote_stop = True
            self.get_logger().warn("Remote STOP received (OUT)")
        elif text == "IN":
            self.remote_stop = False

    def scan_callback(self, scan: LaserScan):
        front = []
        for i, r in enumerate(scan.ranges):
            if math.isnan(r) or r <= 0.0:
                continue

            angle = scan.angle_min + i * scan.angle_increment
            # front sector: [-60°, +60°] (equivalently >=300° or <=60°)
            if angle >= math.radians(300) or angle <= math.radians(60):
                front.append(r)

        self.front_distance = min(front) if front else float('inf')

    def control_loop(self):
        safe = TwistStamped()
        safe.header.stamp = self.get_clock().now().to_msg()
        safe.header.frame_id = self.latest_cmd.header.frame_id  # usually "" is fine

        cmd = self.latest_cmd.twist

        if cmd.linear.x > 0.0 and (self.front_distance < self.stop_distance or self.remote_stop):
            safe.twist.linear.x = 0.0
            safe.twist.angular.z = self.turn_speed
            self.get_logger().warn(f'Obstacle at {self.front_distance:.2f} m or remote stop — ROTATING')
        else:
            safe.twist = cmd

        self.cmd_pub.publish(safe)


def main(args=None):
    rclpy.init(args=args)
    node = SimpleNavSafety()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()