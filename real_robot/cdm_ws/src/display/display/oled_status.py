#!/usr/bin/env python3
import os
import struct
import fcntl

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

FBIOGET_VSCREENINFO = 0x4600


class FbDsiBar(Node):
    def __init__(self):
        super().__init__("fb_dsi_bar")

        # Parameters
        self.declare_parameter("ir_topic", "/ir_sensor")
        self.declare_parameter("disp_topic", "/msg_to_disp")
        self.declare_parameter("refresh_hz", 1.0)
        self.declare_parameter("fb_path", "/dev/fb0")

        self.ir_topic = self.get_parameter("ir_topic").value
        self.disp_topic = self.get_parameter("disp_topic").value
        refresh_hz = float(self.get_parameter("refresh_hz").value)
        self.period = 1.0 / max(refresh_hz, 0.1)
        self.fb_path = self.get_parameter("fb_path").value

        # State
        self.white_count = 0
        self.black_count = 0
        self.pct = None

        # ROS I/O
        self.create_subscription(Bool, self.ir_topic, self.ir_cb, 10)
        self.create_subscription(String, self.disp_topic, self.disp_cb, 10)

        # Framebuffer init
        self.fb = os.open(self.fb_path, os.O_RDWR)

        vinfo = bytearray(160)
        fcntl.ioctl(self.fb, FBIOGET_VSCREENINFO, vinfo, True)
        self.xres = struct.unpack_from("I", vinfo, 0)[0]
        self.yres = struct.unpack_from("I", vinfo, 4)[0]
        self.bpp  = struct.unpack_from("I", vinfo, 24)[0]

        self.stride = int(open("/sys/class/graphics/fb0/stride").read().strip())

        if self.bpp != 16:
            raise RuntimeError(f"Expected 16bpp RGB565 framebuffer, got {self.bpp}bpp")

        self.bytespp = 2
        self.row_bytes = self.xres * self.bytespp
        self.pad_bytes = self.stride - self.row_bytes
        if self.pad_bytes < 0:
            raise RuntimeError(f"Stride {self.stride} < row_bytes {self.row_bytes}")

        self.pad_pixels = self.pad_bytes // self.bytespp

        # Prepacked RGB565 colors (little-endian)
        self.GREEN = self.rgb565(0, 255, 0)
        self.RED   = self.rgb565(255, 0, 0)
        self.YELLOW = self.rgb565(255, 255, 0)
        self.BLUE = self.rgb565(0, 0, 255)

        # Timer
        self.create_timer(self.period, self.update)

        self.get_logger().info(
            f"FB bar started: {self.fb_path} {self.xres}x{self.yres} {self.bpp}bpp stride={self.stride}"
        )

    @staticmethod
    def rgb565(r, g, b) -> bytes:
        return struct.pack("<H", ((r & 0xF8) << 8) |
                                 ((g & 0xFC) << 3) |
                                 (b >> 3))

    def ir_cb(self, msg: Bool):
        if msg.data:
            self.white_count += 1
        else:
            self.black_count += 1

    def disp_cb(self, msg: String):
        try:
            v = int(float(msg.data.strip()))
        except Exception:
            return
        self.pct = max(0, min(100, v))

    def fill(self, color: bytes):
        os.lseek(self.fb, 0, os.SEEK_SET)
        row = color * self.xres + (color * self.pad_pixels if self.pad_pixels else b"")
        for _ in range(self.yres):
            os.write(self.fb, row)

    def update(self):
        if self.pct is None:
            self.fill(self.YELLOW)
            return

        split_y = int(self.yres * (self.pct / 100.0))

        if split_y < 0:
            split_y = 0
        if split_y > self.yres:
            split_y = self.yres

        # green_row = self.GREEN * self.xres + (self.GREEN * self.pad_pixels if self.pad_pixels else b"")
        blue_row = self.BLUE * self.xres + (self.BLUE * self.pad_pixels if self.pad_pixels else b"")
        red_row   = self.RED   * self.xres + (self.RED   * self.pad_pixels if self.pad_pixels else b"")

        os.lseek(self.fb, 0, os.SEEK_SET)

        # Top = GREEN
        for _ in range(split_y):
            os.write(self.fb, blue_row)

        # Bottom = RED
        for _ in range(self.yres - split_y):
            os.write(self.fb, red_row)

    def destroy_node(self):
        try:
            self.fill(self.YELLOW) 
        except Exception:
            pass
        try:
            os.close(self.fb)
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = FbDsiBar()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()