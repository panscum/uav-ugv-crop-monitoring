#!/usr/bin/env python3
"""Synchronized capture from two USB webcams, with optional normalization and preview.

Grabs both cameras back-to-back with a one-frame buffer, gives both frames the
same timestamp, then decodes and publishes them. Replaces two separate usb_cam
nodes, whose timestamps drifted up to ~300 ms apart.

Publishes:
  /stereo_sync/{left,right}/image_raw    (sensor_msgs/Image, bgr8)
  /stereo_sync/{left,right}/camera_info  (from ~/.ros/camera_info/{left,right}.yaml)
  /stereo_sync/preview                   (side-by-side view, only when preview:=true)

Parameters (all optional):
  publish_every  publish every Nth captured pair (default 1)
  normalize      match the right image's brightness to the left and apply CLAHE
                 to both before publishing (default false; can be changed live)
  clahe_clip     CLAHE strength, 0 disables (default 2.0)
  clahe_tiles    CLAHE grid size (default 8)
  hist_match     histogram-match right to left when normalizing (default true)
  preview        publish the side-by-side view on /stereo_sync/preview (default false)
  preview_window also show the side-by-side view in a window on this machine (default false)
  preview_lines  draw horizontal guide lines on the preview (default true)
  preview_scale  preview size relative to the full pair (default 0.5)

Examples:
  python3 stereo_capture.py --ros-args -p normalize:=true -p preview_window:=true
  ros2 param set /stereo_capture normalize false      # compare live
Then apply camera settings (they reset when the cameras are opened):
  ./cam_setup.sh
"""
import os
import threading

import cv2
import rclpy
import yaml
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image

from stereo_image_ops import Normalizer, make_preview


def load_info(path, frame_id):
    info = CameraInfo()
    try:
        with open(path) as f:
            c = yaml.safe_load(f)
        info.width, info.height = c['image_width'], c['image_height']
        info.distortion_model = c.get('distortion_model', 'plumb_bob')
        info.k = c['camera_matrix']['data']
        info.d = c['distortion_coefficients']['data']
        info.r = c['rectification_matrix']['data']
        info.p = c['projection_matrix']['data']
    except FileNotFoundError:
        pass
    info.header.frame_id = frame_id
    return info


class StereoCapture(Node):
    def __init__(self):
        super().__init__('stereo_capture')
        g = lambda n, v: self.declare_parameter(n, v).value
        w, h, fps = g('width', 640), g('height', 480), g('fps', 30)
        self.every = g('publish_every', 1)
        devs = [g('left_device', '/dev/cam_left'), g('right_device', '/dev/cam_right')]
        info_dir = g('camera_info_dir', os.path.expanduser('~/.ros/camera_info'))

        self.normalize = g('normalize', False)
        self.normalizer = Normalizer(g('clahe_clip', 2.0), g('clahe_tiles', 8),
                                     g('hist_match', True))
        self.preview = g('preview', False)
        self.preview_window = g('preview_window', False)
        self.preview_lines = g('preview_lines', True)
        self.preview_scale = g('preview_scale', 0.5)
        self.add_on_set_parameters_callback(self.on_params)

        self.sides = []
        for side, dev in zip(('left', 'right'), devs):
            cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            cap.set(cv2.CAP_PROP_FPS, fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)      # always hand us the newest frame
            if not cap.isOpened():
                raise RuntimeError(f'cannot open {dev}')
            self.sides.append(dict(
                cap=cap,
                info=load_info(os.path.join(info_dir, side + '.yaml'), f'stereo_{side}_optical'),
                img_pub=self.create_publisher(Image, f'/stereo_sync/{side}/image_raw', 5),
                info_pub=self.create_publisher(CameraInfo, f'/stereo_sync/{side}/camera_info', 5)))
        self.preview_pub = self.create_publisher(Image, '/stereo_sync/preview', 2)
        self.bridge = CvBridge()

        # The window must be drawn from the main thread, so the capture thread only
        # stores the latest preview and a timer on the main thread shows it.
        self.latest_preview = None
        self.lock = threading.Lock()
        if self.preview_window:
            self.create_timer(1 / 30, self.show_window)

        threading.Thread(target=self.loop, daemon=True).start()
        self.get_logger().info(
            f'stereo capture running (normalize={self.normalize}, '
            f'preview={self.preview}, preview_window={self.preview_window})')

    def on_params(self, params):
        clahe = {}
        for p in params:
            if p.name == 'normalize':
                self.normalize = bool(p.value)
            elif p.name == 'hist_match':
                self.normalizer.hist_match = bool(p.value)
            elif p.name in ('clahe_clip', 'clahe_tiles'):
                clahe[p.name] = p.value
            elif p.name == 'preview':
                self.preview = bool(p.value)
            elif p.name == 'preview_lines':
                self.preview_lines = bool(p.value)
            elif p.name == 'publish_every':
                self.every = max(1, int(p.value))
        if clahe:
            clip = clahe.get('clahe_clip', self.get_parameter('clahe_clip').value)
            tiles = clahe.get('clahe_tiles', self.get_parameter('clahe_tiles').value)
            self.normalizer.set_clahe(clip, tiles)
        return SetParametersResult(successful=True)

    def loop(self):
        n = 0
        while rclpy.ok():
            ok = [s['cap'].grab() for s in self.sides]      # grab both back-to-back
            stamp = self.get_clock().now().to_msg()          # one shared timestamp
            n += 1
            if not all(ok):
                self.get_logger().warn('grab failed', throttle_duration_sec=2.0)
                continue
            if n % self.every:
                continue
            raw = []
            for s in self.sides:
                ok, frame = s['cap'].retrieve()              # decode after grabbing
                if not ok:
                    break
                raw.append(frame)
            if len(raw) != 2:
                continue

            normalize = self.normalize                       # read once; may change live
            out = self.normalizer(*raw) if normalize else raw

            for s, frame in zip(self.sides, out):
                msg = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
                msg.header.stamp = stamp
                msg.header.frame_id = s['info'].header.frame_id
                s['info'].header.stamp = stamp
                s['img_pub'].publish(msg)
                s['info_pub'].publish(s['info'])

            want_topic = self.preview and self.preview_pub.get_subscription_count() > 0
            if want_topic or self.preview_window:
                view = make_preview(raw, out if normalize else None,
                                    lines=self.preview_lines, scale=self.preview_scale)
                if want_topic:
                    msg = self.bridge.cv2_to_imgmsg(view, 'bgr8')
                    msg.header.stamp = stamp
                    self.preview_pub.publish(msg)
                if self.preview_window:
                    with self.lock:
                        self.latest_preview = view

    def show_window(self):
        with self.lock:
            view = self.latest_preview
        if view is not None:
            cv2.imshow('stereo preview (n = toggle normalize, l = lines)', view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('n'):
            self.set_parameters([Parameter('normalize', value=not self.normalize)])
            self.get_logger().info(f'normalize = {self.normalize}')
        elif key == ord('l'):
            self.preview_lines = not self.preview_lines


def main():
    rclpy.init()
    rclpy.spin(StereoCapture())


if __name__ == '__main__':
    main()
