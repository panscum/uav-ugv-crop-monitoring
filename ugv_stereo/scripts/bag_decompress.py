#!/usr/bin/env python3
"""Turn recorded JPEG camera images back into raw images, for replaying a
field recording through the stereo pipeline at your desk.

  /stereo_sync/{left,right}/image_raw/compressed  ->  /stereo_sync/{left,right}/image_raw

Timestamps are kept, so left and right still pair up exactly. Camera info and
TF come straight from the recording. Don't run stereo_capture.py at the same time.
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image


class BagDecompress(Node):
    def __init__(self):
        super().__init__('bag_decompress')
        self.bridge = CvBridge()
        for side in ('left', 'right'):
            pub = self.create_publisher(Image, f'/stereo_sync/{side}/image_raw', 5)
            self.create_subscription(CompressedImage, f'/stereo_sync/{side}/image_raw/compressed',
                                     lambda m, p=pub: self.on_image(m, p), 5)
        self.get_logger().info('decompressing /stereo_sync/{left,right}/image_raw/compressed')

    def on_image(self, msg, pub):
        frame = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        out = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
        out.header = msg.header
        pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(BagDecompress())


if __name__ == '__main__':
    main()
