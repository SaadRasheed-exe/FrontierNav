#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math

class ScanRangeFixer(Node):
    def __init__(self):
        super().__init__('scan_range_fixer')
        self.sub = self.create_subscription(
            LaserScan, 'scan_raw', self.cb, 10)
        self.pub = self.create_publisher(LaserScan, 'scan', 10)

    def cb(self, msg: LaserScan):
        fixed_val = msg.range_max * 0.99  # Slightly less than max range
        new_ranges = []
        for r in msg.ranges:
            if math.isinf(r) or math.isnan(r) or r > msg.range_max:
                new_ranges.append(fixed_val)
            else:
                new_ranges.append(r)
        msg.ranges = new_ranges
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = ScanRangeFixer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()