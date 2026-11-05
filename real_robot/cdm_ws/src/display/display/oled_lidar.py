#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

import spidev
import lgpio
from PIL import Image, ImageDraw, ImageFont


# ---- OLED CONFIG ----
SPI_BUS = 0
SPI_DEV = 0        # /dev/spidev0.0
DC_PIN  = 25       # GPIO25
RST_PIN = 27       # GPIO27
WIDTH   = 128
HEIGHT  = 128
SPI_HZ  = 8000000
# --------------------


class OledLidar(Node):
    def __init__(self):
        super().__init__("oled_lidar")

        # Parameters 
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("stop_distance", 0.35)
        self.declare_parameter("refresh_hz", 2.0)

        self.scan_topic = self.get_parameter("scan_topic").value
        self.stop_distance = float(self.get_parameter("stop_distance").value)
        refresh_hz = float(self.get_parameter("refresh_hz").value)
        self.refresh_period = 1.0 / max(refresh_hz, 0.1)

        self.front_distance = float("inf")

        # Subscribe to LiDAR
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            qos_profile_sensor_data
        )

        # OLED init
        self.h = lgpio.gpiochip_open(0)
        lgpio.gpio_claim_output(self.h, DC_PIN)
        lgpio.gpio_claim_output(self.h, RST_PIN)

        self.spi = spidev.SpiDev()
        self.spi.open(SPI_BUS, SPI_DEV)
        self.spi.max_speed_hz = SPI_HZ
        self.spi.mode = 0b00

        self.init_display()
        self.font = ImageFont.load_default()

        # Refresh display at low rate 
        self.timer = self.create_timer(self.refresh_period, self.update_display)

        self.get_logger().info(f"OLED LiDAR node started. Subscribing to {self.scan_topic}")

    # ---------- SSD1351 low-level ----------
    def cmd(self, c):
        lgpio.gpio_write(self.h, DC_PIN, 0)
        self.spi.writebytes([c])

    def data(self, d):
        lgpio.gpio_write(self.h, DC_PIN, 1)
        self.spi.writebytes([d] if isinstance(d, int) else d)

    def reset_display(self):
        lgpio.gpio_write(self.h, RST_PIN, 0)
        time.sleep(0.05)
        lgpio.gpio_write(self.h, RST_PIN, 1)
        time.sleep(0.05)

    def init_display(self):
        self.reset_display()
        self.cmd(0xFD); self.data(0x12)
        self.cmd(0xAE)
        self.cmd(0xB3); self.data(0xF1)
        self.cmd(0xCA); self.data(0x7F)   # 128 rows 
        self.cmd(0xA0); self.data(0x74)   # RGB565
        self.cmd(0xA1); self.data(0x00)
        self.cmd(0xA2); self.data(0x00)
        self.cmd(0xAB); self.data(0x01)
        self.cmd(0xB1); self.data(0x32)
        self.cmd(0xB4); self.data([0xA0, 0xB5, 0x55])
        self.cmd(0xC1); self.data([0xC8, 0x80, 0xC8])
        self.cmd(0xC7); self.data(0x0F)
        self.cmd(0xAF)

    def set_window(self, x0, y0, x1, y1):
        self.cmd(0x15); self.data([x0, x1])
        self.cmd(0x75); self.data([y0, y1])
        self.cmd(0x5C)

    @staticmethod
    def rgb888_to_rgb565_bytes(r, g, b):
        hi = (r & 0xF8) | (g >> 5)
        lo = ((g & 0x1C) << 3) | (b >> 3)
        return hi, lo

    def show_image(self, img):
        img = img.convert("RGB")
        px = img.load()

        self.set_window(0, 0, WIDTH - 1, HEIGHT - 1)
        lgpio.gpio_write(self.h, DC_PIN, 1)

        chunk = bytearray()
        chunk_limit = 4096  # required 

        for y in range(HEIGHT):
            for x in range(WIDTH):
                r, g, b = px[x, y]
                hi, lo = self.rgb888_to_rgb565_bytes(r, g, b)
                chunk.append(hi)
                chunk.append(lo)
                if len(chunk) >= chunk_limit:
                    self.spi.writebytes(chunk)
                    chunk.clear()

        if chunk:
            self.spi.writebytes(chunk)

    def clear_black(self):
        img = Image.new("RGB", (WIDTH, HEIGHT), (0, 0, 0))
        self.show_image(img)

    # ---------- LiDAR logic ----------
    def scan_callback(self, scan: LaserScan):
        front = []
        for i, r in enumerate(scan.ranges):
            if math.isnan(r) or r <= 0.0:
                continue
            angle = scan.angle_min + i * scan.angle_increment
            if angle >= math.radians(330) or angle <= math.radians(30):
                front.append(r)
        self.front_distance = min(front) if front else float("inf")

    # ---------- Display update ----------
    def update_display(self):
        img = Image.new("RGB", (WIDTH, HEIGHT), (0, 0, 0))
        draw = ImageDraw.Draw(img)

        draw.text((0, 0), "LIDAR FRONT", font=self.font, fill=(255, 255, 255))

        if self.front_distance == float("inf"):
            draw.text((0, 18), "Distance: --", font=self.font, fill=(255, 255, 0))
            draw.text((0, 34), "NO DATA", font=self.font, fill=(255, 255, 0))
        else:
            d = self.front_distance
            color = (0, 255, 0) if d >= self.stop_distance else (255, 0, 0)
            draw.text((0, 18), f"{d:.2f} m", font=self.font, fill=color)

            state = "CLEAR" if d >= self.stop_distance else "OBSTACLE"
            draw.text((0, 34), state, font=self.font, fill=color)

        draw.text((0, 52), f"Stop<{self.stop_distance:.2f}m", font=self.font, fill=(0, 255, 255))

        self.show_image(img)

    def destroy_node(self):
        try:
            self.clear_black()
        except Exception:
            pass
        try:
            self.spi.close()
        except Exception:
            pass
        try:
            lgpio.gpiochip_close(self.h)
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = OledLidar()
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
