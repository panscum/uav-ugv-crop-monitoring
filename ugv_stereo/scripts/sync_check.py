#!/usr/bin/env python3
"""Print the timestamp difference between left and right frames.

Small values (within about +-70 ms) are normal for free-running webcams.
Hundreds of ms means frames will not pair up in stereo processing.
  python3 sync_check.py [topic_prefix]   (default /stereo_sync)
"""
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class SyncCheck(Node):
    def __init__(self, prefix):
        super().__init__('sync_check')
        self.t = {}
        for side in ('left', 'right'):
            self.create_subscription(Image, f'{prefix}/{side}/image_raw',
                                     lambda m, s=side: self.cb(s, m), qos_profile_sensor_data)

    def cb(self, side, msg):
        self.t[side] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if side == 'right' and 'left' in self.t:
            print(f"right - left = {(self.t['right'] - self.t['left']) * 1000:9.1f} ms")


def main():
    rclpy.init()
    rclpy.spin(SyncCheck(sys.argv[1] if len(sys.argv) > 1 else '/stereo_sync'))


if __name__ == '__main__':
    main()
