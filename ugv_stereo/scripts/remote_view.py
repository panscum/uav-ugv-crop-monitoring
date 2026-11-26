#!/usr/bin/env python3
"""Small, rate-limited versions of the stereo topics for viewing over Wi-Fi.

Publishes:
  /remote/left/compressed       left camera, JPEG, half size        (sensor_msgs/CompressedImage)
  /remote/disparity/compressed  coloured depth with a distance scale (sensor_msgs/CompressedImage)
  /remote/points                thinned point cloud                  (sensor_msgs/PointCloud2)

Each is only produced while something (e.g. Foxglove) is subscribed.

Parameters: rate (Hz, default 5), cloud_rate (Hz, default 2), max_points
(default 15000), jpeg_quality (default 70), image_scale (default 0.5),
image_topic (default /stereo_sync/left/image_raw), depth_topic (default empty:
colour /disparity; set it to a depth image topic, e.g. the RealSense's
/camera/camera/depth/image_rect_raw, to colour that instead).
"""
import array
import time

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, PointCloud2
from stereo_msgs.msg import DisparityImage

from remote_view_ops import colorize_depth, colorize_disparity, encode_jpeg, thin_cloud

# Reliable, newest message only. Best-effort delivery (the usual sensor-data
# setting) silently drops large messages such as a 4.9 MB point cloud: if any
# network fragment is lost, the whole message is discarded.
LATEST_RELIABLE = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)


class RemoteView(Node):
    def __init__(self):
        super().__init__('remote_view')
        g = lambda n, v: self.declare_parameter(n, v).value
        self.period = 1.0 / g('rate', 5.0)
        self.cloud_period = 1.0 / g('cloud_rate', 2.0)
        self.max_points = g('max_points', 15000)
        self.quality = g('jpeg_quality', 70)
        self.scale = g('image_scale', 0.5)
        self.bridge = CvBridge()
        self.last = {}

        self.left_pub = self.create_publisher(CompressedImage, '/remote/left/compressed', 2)
        self.disp_pub = self.create_publisher(CompressedImage, '/remote/disparity/compressed', 2)
        self.cloud_pub = self.create_publisher(PointCloud2, '/remote/points', 2)
        image_topic = g('image_topic', '/stereo_sync/left/image_raw')
        depth_topic = g('depth_topic', '')
        self.create_subscription(Image, image_topic, self.on_left, LATEST_RELIABLE)
        if depth_topic:
            self.create_subscription(Image, depth_topic, self.on_depth, LATEST_RELIABLE)
        else:
            self.create_subscription(DisparityImage, '/disparity', self.on_disparity, LATEST_RELIABLE)
        self.create_subscription(PointCloud2, '/points2', self.on_cloud, LATEST_RELIABLE)
        self.get_logger().info('remote view running: /remote/left/compressed, '
                               '/remote/disparity/compressed, /remote/points')

    def due(self, key, period, pub):
        if pub.get_subscription_count() == 0:
            return False
        now = time.monotonic()
        if now - self.last.get(key, 0.0) < period:
            return False
        self.last[key] = now
        return True

    def publish_jpeg(self, pub, header, data):
        if data is None:
            return
        msg = CompressedImage()
        msg.header = header
        msg.format = 'jpeg'
        msg.data = array.array('B', data)
        pub.publish(msg)

    def on_left(self, msg):
        if self.due('left', self.period, self.left_pub):
            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.publish_jpeg(self.left_pub, msg.header, encode_jpeg(img, self.quality, self.scale))

    def on_disparity(self, msg):
        if self.due('disp', self.period, self.disp_pub):
            disp = self.bridge.imgmsg_to_cv2(msg.image, '32FC1')
            img, _ = colorize_disparity(disp, msg.min_disparity, msg.max_disparity,
                                        f=msg.f, baseline=msg.t, scale=self.scale)
            self.publish_jpeg(self.disp_pub, msg.image.header, encode_jpeg(img, self.quality))

    def on_depth(self, msg):
        if self.due('disp', self.period, self.disp_pub):
            depth = self.bridge.imgmsg_to_cv2(msg, 'passthrough')       # 16UC1 mm or 32FC1 m
            img, _ = colorize_depth(depth, scale=self.scale)
            self.publish_jpeg(self.disp_pub, msg.header, encode_jpeg(img, self.quality))

    def on_cloud(self, msg):
        if not self.due('cloud', self.cloud_period, self.cloud_pub):
            return
        x_offset = next(f.offset for f in msg.fields if f.name == 'x')
        data, n = thin_cloud(msg.data, msg.point_step, x_offset, self.max_points)
        out = PointCloud2()
        out.header = msg.header
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.height, out.width = 1, n
        out.row_step = n * msg.point_step
        out.is_dense = True
        out.data = array.array('B', data)
        self.cloud_pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(RemoteView())


if __name__ == '__main__':
    main()
