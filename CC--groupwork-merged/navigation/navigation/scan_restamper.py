#!/usr/bin/env python3
"""Scan Timestamp Correction
This functionality updates /scan message timestamps to match the wall-clock time, ensuring compatibility with Nav2 costmaps, which require synchronized timing for accurate obstacle representation."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

class ScanRestamper(Node):
    def __init__(self):
        super().__init__('scan_restamper')
        self.sub = self.create_subscription(LaserScan, '/scan_raw', self.cb, 10)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.get_logger().info('Scan restamper: /scan_raw -> /scan (wall clock)')

    def cb(self, msg):
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)

def main():
    rclpy.init()
    rclpy.spin(ScanRestamper())

if __name__ == '__main__':
    main()
