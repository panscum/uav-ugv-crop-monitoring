#!/usr/bin/env python3
"""Rectification, disparity and point cloud from stereo_capture.py's images.

Replaces stereo_image_proc. It uses the same OpenCV SGBM matcher, but in its
multithreaded 3-way mode, which stereo_image_proc can't select: about 4x faster
on the Orange Pi 5 Plus (8 cores) with the same coverage. It publishes the same
topics, so RViz, disparity_view and the corridor follower work unchanged.

Subscribes:
  /stereo_sync/{left,right}/image_raw, /stereo_sync/{left,right}/camera_info
Publishes:
  /disparity                          (stereo_msgs/DisparityImage; invalid = -1)
  /points2                            (sensor_msgs/PointCloud2, organized, x y z rgb,
                                       frame stereo_left_optical; NaN where no depth)
  /stereo_sync/left/image_rect_color  (only encoded while something subscribes)

  python3 scripts/stereo_depth.py --ros-args --params-file config/stereo_depth.yaml
  ros2 param set /stereo_depth uniqueness_ratio 10.0     # change live
"""
import array
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from stereo_msgs.msg import DisparityImage

from stereo_depth_ops import CLOUD_DTYPE, Matcher, Rectifier, calib_from_info, disparity_to_xyz, pack_cloud

MATCHER_PARAMS = {
    'sgbm_mode': '3way', 'correlation_window_size': 11, 'P1': 968.0, 'P2': 3872.0,
    'min_disparity': 0, 'disparity_range': 128, 'uniqueness_ratio': 5.0, 'speckle_size': 50,
    'speckle_range': 4, 'disp12_max_diff': 2, 'drop_saturated': True,
}
CLOUD_FIELDS = [PointField(name=n, offset=CLOUD_DTYPE.fields[n][1], datatype=PointField.FLOAT32, count=1)
                for n in ('x', 'y', 'z', 'rgb')]


class StereoDepth(Node):
    def __init__(self):
        super().__init__('stereo_depth')
        for name, default in MATCHER_PARAMS.items():
            self.declare_parameter(name, default)
        self.max_depth = self.declare_parameter('max_depth', 10.0).value
        self.threads = self.declare_parameter('threads', 0).value
        if self.threads > 0:
            cv2.setNumThreads(self.threads)
        self.matcher = self.make_matcher()
        self.add_on_set_parameters_callback(self.on_params)

        self.bridge = CvBridge()
        self.info = {'left': None, 'right': None}
        self.info_key = None
        self.rect = None
        self.images = {'left': {}, 'right': {}}     # stamp -> Image, a few recent ones per side
        self.pair = None                            # newest complete pair, waiting to be processed
        self.cv = threading.Condition()

        for side in ('left', 'right'):
            self.create_subscription(Image, f'/stereo_sync/{side}/image_raw',
                                     lambda m, s=side: self.on_image(s, m), 2)
            self.create_subscription(CameraInfo, f'/stereo_sync/{side}/camera_info',
                                     lambda m, s=side: self.info.__setitem__(s, m), 2)
        self.disp_pub = self.create_publisher(DisparityImage, '/disparity', 2)
        self.cloud_pub = self.create_publisher(PointCloud2, '/points2', 2)
        self.rect_pub = self.create_publisher(Image, '/stereo_sync/left/image_rect_color', 2)

        self.stats = dict(n=0, ms=0.0, valid=0.0, t0=time.monotonic())
        threading.Thread(target=self.worker, daemon=True).start()
        self.get_logger().info(f'stereo depth running (sgbm_mode={self.get_parameter("sgbm_mode").value}, '
                               f'OpenCV threads={cv2.getNumThreads()})')

    # ---------------------------------------------------------------- parameters
    def make_matcher(self):
        p = {n: self.get_parameter(n).value for n in MATCHER_PARAMS}
        return Matcher(mode=p.pop('sgbm_mode'), **p)

    def on_params(self, params):
        changed = {p.name: p.value for p in params}
        if 'max_depth' in changed:
            self.max_depth = float(changed['max_depth'])
        if not set(changed) & set(MATCHER_PARAMS):
            return SetParametersResult(successful=True)
        values = {n: changed.get(n, self.get_parameter(n).value) for n in MATCHER_PARAMS}
        try:
            matcher = Matcher(mode=values.pop('sgbm_mode'), **values)
        except ValueError as e:
            return SetParametersResult(successful=False, reason=str(e))
        self.matcher = matcher
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ inputs
    def on_image(self, side, msg):
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        mine, other = self.images[side], self.images['right' if side == 'left' else 'left']
        mine[key] = msg
        while len(mine) > 4:
            mine.pop(next(iter(mine)))
        if key in other:                           # stereo_capture gives both frames one stamp
            pair = (mine.pop(key), other.pop(key)) if side == 'left' else (other.pop(key), mine.pop(key))
            with self.cv:
                self.pair = pair                   # an unprocessed older pair is dropped
                self.cv.notify()

    def rectifier(self):
        li, ri = self.info['left'], self.info['right']
        if li is None or ri is None or not any(li.p) or not any(ri.p):
            return None
        key = (tuple(li.k), tuple(li.d), tuple(li.r), tuple(li.p),
               tuple(ri.k), tuple(ri.d), tuple(ri.r), tuple(ri.p))
        if key != self.info_key:
            self.rect = Rectifier(calib_from_info(li.k, li.d, li.r, li.p, li.width, li.height),
                                  calib_from_info(ri.k, ri.d, ri.r, ri.p, ri.width, ri.height))
            self.info_key = key
            self.get_logger().info(f'calibration loaded: f={self.rect.f:.1f} px, '
                                   f'baseline={self.rect.baseline * 1000:.1f} mm')
        return self.rect

    # -------------------------------------------------------------- processing
    def worker(self):
        while rclpy.ok():
            with self.cv:
                self.cv.wait_for(lambda: self.pair is not None, timeout=1.0)
                pair, self.pair = self.pair, None
            if pair is None:
                continue
            rect = self.rectifier()
            if rect is None:
                self.get_logger().warn('waiting for a calibrated camera_info on both cameras',
                                       throttle_duration_sec=5.0)
                continue
            try:
                self.process(pair, rect)
            except Exception as e:                 # keep running; report and carry on
                self.get_logger().error(f'frame failed: {e}', throttle_duration_sec=5.0)

    def process(self, pair, rect):
        t0 = time.monotonic()
        lmsg, rmsg = pair
        left = rect.rectify(self.bridge.imgmsg_to_cv2(lmsg, 'bgr8'), 'left')
        right = rect.rectify(self.bridge.imgmsg_to_cv2(rmsg, 'mono8'), 'right')
        matcher = self.matcher                      # may be swapped live
        disp = matcher.compute(cv2.cvtColor(left, cv2.COLOR_BGR2GRAY), right)
        header = lmsg.header
        h, w = disp.shape

        out = DisparityImage(header=header, f=float(rect.f), t=float(rect.baseline),
                             min_disparity=float(matcher.min_disparity),
                             max_disparity=matcher.max_disparity, delta_d=1.0 / 16)
        out.image = self.bridge.cv2_to_imgmsg(disp, '32FC1')
        out.image.header = header
        out.valid_window.x_offset = matcher.min_disparity + matcher.disparity_range
        out.valid_window.width = max(0, w - out.valid_window.x_offset)
        out.valid_window.height = h
        self.disp_pub.publish(out)

        if self.cloud_pub.get_subscription_count():
            cloud = pack_cloud(disparity_to_xyz(disp, rect, self.max_depth), left)
            msg = PointCloud2(header=header, height=h, width=w, fields=CLOUD_FIELDS,
                              is_bigendian=False, point_step=CLOUD_DTYPE.itemsize,
                              row_step=CLOUD_DTYPE.itemsize * w, is_dense=False)
            # array.array is copied in one go; assigning bytes makes rclpy check every byte (~0.5 s)
            msg.data = array.array('B', cloud.tobytes())
            self.cloud_pub.publish(msg)

        if self.rect_pub.get_subscription_count():
            img = self.bridge.cv2_to_imgmsg(left, 'bgr8')
            img.header = header
            self.rect_pub.publish(img)

        s = self.stats
        s['n'] += 1
        s['ms'] += (time.monotonic() - t0) * 1000
        s['valid'] += float((disp[:, out.valid_window.x_offset:] > 0).mean())
        elapsed = time.monotonic() - s['t0']
        if elapsed >= 10.0:
            self.get_logger().info(f'{s["n"] / elapsed:.1f} Hz, {s["ms"] / s["n"]:.0f} ms per frame, '
                                   f'{100 * s["valid"] / s["n"]:.0f}% of usable pixels have depth')
            self.stats = dict(n=0, ms=0.0, valid=0.0, t0=time.monotonic())


def main():
    rclpy.init()
    rclpy.spin(StereoDepth())


if __name__ == '__main__':
    main()
