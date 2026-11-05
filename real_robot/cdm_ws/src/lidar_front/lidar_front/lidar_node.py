import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
import math

class LidarFront(Node):
    def __init__(self):
        super().__init__('lidar_front')

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('LiDAR front reader started')

    def scan_callback(self, scan):
        front_distances = []

        for i, r in enumerate(scan.ranges):
            if math.isnan(r) or r <= 0.0:
                continue

            angle = scan.angle_min + i * scan.angle_increment

            # Front window: ±5 degrees around 0 rad
            if angle >= math.radians(355) or angle <= math.radians(5):
                front_distances.append(r)

        if front_distances:
            front_distance = min(front_distances)
            self.get_logger().info(f'Front distance: {front_distance:.2f} m')
        else:
            self.get_logger().info('Front distance: no valid data')

def main():
    rclpy.init()
    node = LidarFront()
    rclpy.spin(node)
    rclpy.shutdown()
