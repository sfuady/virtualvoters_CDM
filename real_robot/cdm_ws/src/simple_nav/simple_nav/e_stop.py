import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
import sys
import termios
import tty
import threading


class EmergencyStop(Node):
    def __init__(self):
        super().__init__('e_stop')

        # Subscribe to safe velocity commands (TwistStamped)
        self.sub = self.create_subscription(
            TwistStamped,
            '/cmd_vel_safe',
            self.cmd_callback,
            10
        )

        # Final command to robot (TwistStamped)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        self.estop_active = False
        self.running = True

        self.get_logger().info(
            'Emergency Stop Node\n'
            's : STOP robot immediately\n'
            'r : Resume motion\n'
            'Ctrl+C : Exit'
        )

        self.keyboard_thread = threading.Thread(
            target=self.keyboard_listener,
            daemon=True
        )
        self.keyboard_thread.start()

    def publish_stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = 0.0
        msg.twist.linear.y = 0.0
        msg.twist.linear.z = 0.0
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = 0.0
        self.pub.publish(msg)

    def cmd_callback(self, msg: TwistStamped):
        if self.estop_active:
            self.publish_stop()
            return

        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = msg.header.frame_id  
        out.twist = msg.twist
        self.pub.publish(out)

    def keyboard_listener(self):
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)

        try:
            tty.setraw(fd)
            while rclpy.ok() and self.running:
                key = sys.stdin.read(1)

                if key == 's':
                    self.estop_active = True
                    self.publish_stop()
                    self.get_logger().warn('!!! EMERGENCY STOP ACTIVATED !!!')

                elif key == 'r':
                    self.estop_active = False
                    self.get_logger().info('Emergency stop released — robot can move')

                elif key == '\x03':  # Ctrl+C
                    self.get_logger().info('Ctrl+C pressed, shutting down e-stop')
                    self.running = False
                    rclpy.shutdown()
                    break

        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    def destroy_node(self):
        self.running = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EmergencyStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()