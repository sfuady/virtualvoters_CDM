import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
import gpiod
import random

class IRSensor(Node):
    def __init__(self):
        super().__init__('ir_sensor')

        # Publisher
        self.publisher = self.create_publisher(Bool, '/ir_sensor', 10)

        # GPIO setup
        self.chip = gpiod.Chip('gpiochip0')
        self.line = self.chip.get_line(4)  # GPIO4 (Pin 7)
        self.line.request(
            consumer='ir_sensor',
            type=gpiod.LINE_REQ_DIR_IN
        )

        # Counters
        self.count_0 = 0
        self.count_1 = 0

        self.prev_value = 0

        # Timer: sample every 0.1 seconds
        self.timer = self.create_timer(0.1, self.read_and_publish)

        self.get_logger().info('IR sensor node started (real GPIO, 0.1s sampling)')

    def read_and_publish(self):
        value = self.line.get_value() 

        # Publish value
        msg = Bool()
        msg.data = bool(value)
        self.publisher.publish(msg)

        # Count values
        if value == 0:
            self.count_0 += 1
        else:
            self.count_1 += 1

        # Log counts
        self.get_logger().info(
            f'IR value: {value} | count_0: {self.count_0}, count_1: {self.count_1}'
        )

def main():
    rclpy.init()
    node = IRSensor()
    rclpy.spin(node)
    rclpy.shutdown()

