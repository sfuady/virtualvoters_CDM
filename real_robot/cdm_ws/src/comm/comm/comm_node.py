#!/usr/bin/env python3
import socket
import threading
import time
import random
import queue

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class CommNode(Node):
    def __init__(self):
        super().__init__('comm_node')

        # Parameters
        self.declare_parameter('robot_id', 6)
        self.declare_parameter('hub_ip', '0.0.0.0')  # Replace with hub's IP address.
        self.declare_parameter('hub_port', 6000)
        self.declare_parameter('retry_delay', 2.0)
        self.declare_parameter('interval', 2.0)      # test send interval
        self.declare_parameter('self_test', False)    # generate random msgs if True
        self.declare_parameter('tx_queue_size', 500)

        self.robot_id = int(self.get_parameter('robot_id').value)
        self.hub_ip = str(self.get_parameter('hub_ip').value)
        self.hub_port = int(self.get_parameter('hub_port').value)
        self.retry_delay = float(self.get_parameter('retry_delay').value)
        self.interval = float(self.get_parameter('interval').value)
        self.self_test = bool(self.get_parameter('self_test').value)
        self.tx_queue = queue.Queue(maxsize=int(self.get_parameter('tx_queue_size').value))

        # Publish received messages 
        self.pub_rx = self.create_publisher(String, 'msg_received', 50)

        # Allow other nodes to send 
        self.sub_tx = self.create_subscription(String, 'msg_to_send', self._on_msg_to_send, 50)

        self._shutdown = threading.Event()
        self._conn_thread = threading.Thread(target=self._connection_loop, daemon=True)
        self._conn_thread.start()

        # Self-test timer: generate messages without any other node
        if self.self_test:
            self.create_timer(self.interval, self._self_test_tick)
            self.get_logger().info("Self-test enabled: generating random outgoing messages")
        else:
            self.get_logger().info("Self-test disabled: waiting for /msg_to_send")

    def _on_msg_to_send(self, msg: String):
        """Incoming ROS message to be sent to hub."""
        try:
            # print("[ROS RX /msg_to_send]", msg.data)
            self.tx_queue.put_nowait(msg.data)
        except queue.Full:
            self.get_logger().warn("TX queue full, dropping outgoing message")

    def _make_test_message(self) -> str:
        return f"{self.robot_id} {random.randint(0,1)}"

    def _self_test_tick(self):
        """Timer callback: push a test message into the queue."""
        try:
            self.tx_queue.put_nowait(self._make_test_message())
        except queue.Full:
            pass

    def _connect_to_hub(self):
        """Block until connected or shutting down."""
        while rclpy.ok() and not self._shutdown.is_set():
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.connect((self.hub_ip, self.hub_port))
                print("[CLIENT] Connected to hub")
                return s
            except Exception:
                print("[CLIENT] Retry connect...")
                time.sleep(self.retry_delay)
        return None

    def _receiver_loop(self, sock: socket.socket, stop_event: threading.Event):
        """Receive messages until socket dies or stop_event is set."""
        buf = b""
        try:
            while rclpy.ok() and not self._shutdown.is_set() and not stop_event.is_set():
                data = sock.recv(1024)
                if not data:
                    raise ConnectionError("hub closed connection")
                buf += data

                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    text = raw.decode(errors="replace").strip()
                    if text:
                        # print("[RECV]", text)
                        self.pub_rx.publish(String(data=text))
        except Exception as e:
            print("[RECV] connection lost:", e)
        finally:
            stop_event.set()

    def _sender_loop(self, sock: socket.socket, stop_event: threading.Event):
        """Send queued messages to hub until stop_event is set."""
        try:
            while rclpy.ok() and not self._shutdown.is_set() and not stop_event.is_set():
                try:
                    msg = self.tx_queue.get(timeout=0.2)
                except queue.Empty:
                    continue

                sock.sendall((msg + "\n").encode())
                # print("[SEND]", msg)  
        except Exception as e:
            print("[SEND] connection lost:", e)
        finally:
            stop_event.set()

    def _connection_loop(self):
        while rclpy.ok() and not self._shutdown.is_set():
            sock = self._connect_to_hub()
            if sock is None:
                break

            stop_event = threading.Event()
            try:
                # Register ID every time we connect
                sock.sendall(f"ID {self.robot_id}\n".encode())

                threading.Thread(target=self._receiver_loop, args=(sock, stop_event), daemon=True).start()
                threading.Thread(target=self._sender_loop, args=(sock, stop_event), daemon=True).start()

                while rclpy.ok() and not self._shutdown.is_set() and not stop_event.is_set():
                    time.sleep(0.05)

            finally:
                stop_event.set()
                try:
                    sock.close()
                except:
                    pass
                print("[CLIENT] Disconnected. Reconnecting...")
                time.sleep(self.retry_delay)

    def destroy_node(self):
        self._shutdown.set()
        super().destroy_node()


def main():
    rclpy.init()
    node = CommNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
