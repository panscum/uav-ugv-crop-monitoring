#!/usr/bin/env python3
"""Synchronized capture from two USB webcams.

Grabs both cameras back-to-back with a one-frame buffer, gives both frames the
same timestamp, then decodes and publishes them. Replaces two separate usb_cam
nodes, whose timestamps drifted up to ~300 ms apart.

Publishes:
  /stereo_sync/{left,right}/image_raw    (sensor_msgs/Image, bgr8)
  /stereo_sync/{left,right}/camera_info  (from ~/.ros/camera_info/{left,right}.yaml)

Run, then apply camera settings (they reset when the cameras are opened):
  python3 stereo_capture.py --ros-args -p publish_every:=1
  ./cam_setup.sh
"""
import os
import threading

import cv2
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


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
        self.bridge = CvBridge()
        threading.Thread(target=self.loop, daemon=True).start()
        self.get_logger().info('stereo capture running')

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
            for s in self.sides:
                ok, frame = s['cap'].retrieve()              # decode after grabbing
                if not ok:
                    continue
                msg = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
                msg.header.stamp = stamp
                msg.header.frame_id = s['info'].header.frame_id
                s['info'].header.stamp = stamp
                s['img_pub'].publish(msg)
                s['info_pub'].publish(s['info'])


def main():
    rclpy.init()
    rclpy.spin(StereoCapture())


if __name__ == '__main__':
    main()
