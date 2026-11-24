#!/usr/bin/env python3
"""Synchronized capture from two USB webcams, with camera settings, optional
normalization and a side-by-side preview.

Grabs both cameras back-to-back with a one-frame buffer, gives both frames the
same timestamp, then decodes and publishes them. Replaces two separate usb_cam
nodes, whose timestamps drifted up to ~300 ms apart.

Camera settings (fixed focus, manual exposure/gain/white balance, flicker
filter) are applied by this node once the cameras are streaming, because the
cameras reset them when they are opened. They are re-checked every few seconds
and re-applied if the camera changes them. Optionally the right camera's gain
is adjusted continuously so its brightness matches the left camera's.

Automatic exposure (auto_exposure:=true) adjusts both cameras together from the
left camera's brightness, for outdoor use where the light changes; the right
camera's gain is then matched as usual.

Publishes:
  /stereo_sync/{left,right}/image_raw             (sensor_msgs/Image, bgr8)
  /stereo_sync/{left,right}/image_raw/compressed  (sensor_msgs/CompressedImage, JPEG;
                                                   only encoded while something subscribes,
                                                   e.g. a bag recording)
  /stereo_sync/{left,right}/camera_info           (from ~/.ros/camera_info/{left,right}.yaml)
  /stereo_sync/preview                            (side-by-side view, only when preview:=true)

See the README for all parameters. Examples:
  python3 stereo_capture.py
  python3 stereo_capture.py --ros-args -p normalize:=true -p preview_window:=true
  ros2 param set /stereo_capture right_gain 160        # change live
"""
import array
import os
import threading
import time

import cv2
import rclpy
import yaml
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from camera_controls import CameraSettings, V4L2Camera, desired_settings, next_exposure_gain, next_gain
from stereo_image_ops import Normalizer, make_preview

# parameters that change a camera setting: name -> (side, control)
CAMERA_PARAMS = {
    'left_exposure': ('left', 'exposure_absolute'), 'right_exposure': ('right', 'exposure_absolute'),
    'left_gain': ('left', 'gain'), 'right_gain': ('right', 'gain'),
}
SHARED_CAMERA_PARAMS = {
    'white_balance': 'white_balance_temperature', 'focus': 'focus_absolute',
    'brightness': 'brightness', 'power_line_frequency': 'power_line_frequency',
}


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

        # camera settings
        self.apply_settings = g('apply_settings', True)
        exposure = {'left': g('left_exposure', 300), 'right': g('right_exposure', 312)}
        gain = {'left': g('left_gain', 100), 'right': g('right_gain', 100)}
        shared = dict(white_balance=g('white_balance', 5000), focus=g('focus', 0),
                      brightness=g('brightness', 128),
                      power_line_frequency=g('power_line_frequency', 1))
        self.check_every = g('settings_check_sec', 2.0)
        self.match_gain = g('match_gain', True)
        self.auto_exposure = g('auto_exposure', False)
        self.target_brightness = g('target_brightness', 110.0)
        self.max_auto_exposure = g('max_auto_exposure', 312)
        self.max_auto_gain = g('max_auto_gain', 192)
        self.jpeg_quality = g('jpeg_quality', 90)

        # normalization and preview
        self.normalize = g('normalize', False)
        self.normalizer = Normalizer(g('clahe_clip', 0.0), g('clahe_tiles', 2),
                                     g('hist_match', True), max_stretch=g('max_stretch', 2.0))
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
                name=side, cap=cap,
                settings=CameraSettings(V4L2Camera(dev), desired_settings(exposure[side], gain[side], **shared)),
                info=load_info(os.path.join(info_dir, side + '.yaml'), f'stereo_{side}_optical'),
                img_pub=self.create_publisher(Image, f'/stereo_sync/{side}/image_raw', 5),
                jpg_pub=self.create_publisher(CompressedImage, f'/stereo_sync/{side}/image_raw/compressed', 5),
                info_pub=self.create_publisher(CameraInfo, f'/stereo_sync/{side}/camera_info', 5)))
        self.cams = {s['name']: s['settings'] for s in self.sides}
        self.preview_pub = self.create_publisher(Image, '/stereo_sync/preview', 2)
        self.bridge = CvBridge()
        self.check_calibration(info_dir)

        self.frames = 0
        self.mean = {'left': None, 'right': None}   # running average brightness of raw frames
        self.pending = []                            # camera setting changes from parameters
        self.lock = threading.Lock()

        # The window must be drawn from the main thread, so the capture thread only
        # stores the latest preview and a timer on the main thread shows it.
        self.latest_preview = None
        if self.preview_window:
            self.create_timer(1 / 30, self.show_window)

        threading.Thread(target=self.loop, daemon=True).start()
        if self.apply_settings:
            threading.Thread(target=self.settings_loop, daemon=True).start()
        self.get_logger().info(
            f'stereo capture running (camera settings={"on" if self.apply_settings else "off"}, '
            f'match_gain={self.match_gain}, auto_exposure={self.auto_exposure}, '
            f'normalize={self.normalize})')

    def check_calibration(self, info_dir):
        """Warn loudly when the calibration is missing or doesn't match the cameras.

        Either problem otherwise shows up only later, as stereo_image_proc
        producing no rectified images or a nonsense point cloud.
        """
        for s in self.sides:
            path = os.path.join(info_dir, s['name'] + '.yaml')
            info, cap = s['info'], s['cap']
            size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            if not any(info.k):
                self.get_logger().error(
                    f'no calibration in {path}: camera_info will be empty and stereo_image_proc '
                    'cannot rectify. Calibrate first (README: Calibration).')
            elif (info.width, info.height) != size:
                self.get_logger().error(
                    f'{path} is for {info.width}x{info.height} but the {s["name"]} camera delivers '
                    f'{size[0]}x{size[1]}: the depth will be wrong. Recalibrate at this resolution '
                    'or set width/height to match.')
        self.get_logger().info('to check the calibration still fits: python3 scripts/rect_check.py')

    # ---------------------------------------------------------------- parameters
    def on_params(self, params):
        clahe = {}
        for p in params:
            if p.name == 'normalize':
                self.normalize = bool(p.value)
            elif p.name == 'hist_match':
                self.normalizer.hist_match = bool(p.value)
            elif p.name == 'max_stretch':
                self.normalizer.max_stretch = float(p.value)
            elif p.name in ('clahe_clip', 'clahe_tiles'):
                clahe[p.name] = p.value
            elif p.name == 'preview':
                self.preview = bool(p.value)
            elif p.name == 'preview_lines':
                self.preview_lines = bool(p.value)
            elif p.name == 'publish_every':
                self.every = max(1, int(p.value))
            elif p.name == 'match_gain':
                self.match_gain = bool(p.value)
            elif p.name == 'auto_exposure':
                self.auto_exposure = bool(p.value)
            elif p.name == 'target_brightness':
                self.target_brightness = float(p.value)
            elif p.name == 'max_auto_exposure':
                self.max_auto_exposure = int(p.value)
            elif p.name == 'max_auto_gain':
                self.max_auto_gain = int(p.value)
            elif p.name == 'jpeg_quality':
                self.jpeg_quality = int(p.value)
            elif p.name in CAMERA_PARAMS:
                with self.lock:
                    self.pending.append(CAMERA_PARAMS[p.name] + (int(p.value),))
            elif p.name in SHARED_CAMERA_PARAMS:
                with self.lock:
                    for side in ('left', 'right'):
                        self.pending.append((side, SHARED_CAMERA_PARAMS[p.name], int(p.value)))
        if clahe:
            clip = clahe.get('clahe_clip', self.get_parameter('clahe_clip').value)
            tiles = clahe.get('clahe_tiles', self.get_parameter('clahe_tiles').value)
            self.normalizer.set_clahe(clip, tiles)
        return SetParametersResult(successful=True)

    # ---------------------------------------------------------- camera settings
    def apply_all(self, reason):
        for side, cam in self.cams.items():
            for note in cam.apply():
                self.get_logger().warn(f'{side} camera: {note}')
        self.get_logger().info(f'camera settings applied ({reason})')

    def settings_loop(self):
        # The cameras reset their controls when streaming starts, so wait for frames.
        while rclpy.ok() and self.frames < 10:
            time.sleep(0.1)
        try:
            self.apply_all('cameras streaming')
        except FileNotFoundError:
            self.get_logger().error('v4l2-ctl not found: install v4l-utils. Camera settings disabled.')
            return
        last_check = last_match = time.monotonic()
        while rclpy.ok():
            time.sleep(0.2)
            with self.lock:
                pending, self.pending = self.pending, []
            for side, control, value in pending:
                actual = self.cams[side].set_value(control, value)
                self.get_logger().info(f'{side} camera: {control} = {actual} (requested {value})')
            now = time.monotonic()
            if self.check_every > 0 and now - last_check >= self.check_every:
                last_check = now
                for side, cam in self.cams.items():
                    drifted = cam.drifted()
                    if drifted:
                        self.get_logger().warn(f'{side} camera changed {", ".join(drifted)}; re-applying')
                        for note in cam.apply():
                            self.get_logger().warn(f'{side} camera: {note}')
            if now - last_match >= 1.0:
                last_match = now
                if self.auto_exposure:
                    self.step_auto_exposure()
                if self.match_gain:
                    self.step_gain_match()

    def step_gain_match(self):
        left, right = self.mean['left'], self.mean['right']
        if left is None or right is None:
            return
        cam = self.cams['right']
        gain = cam.expected.get('gain', cam.value('gain'))
        new = next_gain(gain, left, right)
        if new is not None:
            cam.set_value('gain', new)
            self.get_logger().debug(f'right gain {gain} -> {new} (brightness L {left:.0f}, R {right:.0f})')
        elif gain >= 255 and left / max(right, 1) > 1.15:
            fix = ('raise max_auto_exposure or add light' if self.auto_exposure else 'raise right_exposure')
            self.get_logger().warn(f'right camera is at maximum gain and still darker than the left: {fix}',
                                   throttle_duration_sec=30.0)

    def step_auto_exposure(self):
        left, right = self.cams['left'], self.cams['right']
        exposure = left.value('exposure_absolute')
        gain = left.expected.get('gain', left.value('gain'))
        new = next_exposure_gain(exposure, gain, self.mean['left'], self.target_brightness,
                                 max_exposure=self.max_auto_exposure, max_gain=self.max_auto_gain)
        if new is None:
            m = self.mean['left']
            if m is not None and m < self.target_brightness * 0.7:
                self.get_logger().warn('auto exposure at its limits and still dark: raise max_auto_exposure '
                                       'or max_auto_gain, or add light', throttle_duration_sec=30.0)
            return
        new_exposure, new_gain = new
        if new_exposure != exposure:
            for cam in (left, right):                        # both cameras share the exposure step
                cam.set_value('exposure_absolute', new_exposure)
        if new_gain != gain:
            left.set_value('gain', new_gain)
        self.get_logger().info(f'auto exposure: exposure {new_exposure}, left gain {new_gain} '
                               f'(brightness {self.mean["left"]:.0f}, target {self.target_brightness:.0f})',
                               throttle_duration_sec=5.0)

    # ------------------------------------------------------------------ capture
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
            self.frames += 1

            for side, frame in zip(('left', 'right'), raw):  # brightness for gain matching
                m = float(frame[::8, ::8].mean())
                prev = self.mean[side]
                self.mean[side] = m if prev is None else 0.7 * prev + 0.3 * m

            normalize = self.normalize                       # read once; may change live
            out = self.normalizer(*raw) if normalize else raw
            if normalize and self.normalizer.limited:
                self.get_logger().warn(
                    f'right image needs {self.normalizer.stretch:.1f}x contrast stretch; limited to '
                    f'{self.normalizer.max_stretch:.1f}x. Fix the camera exposure or gain instead.',
                    throttle_duration_sec=10.0)

            for s, frame in zip(self.sides, out):
                msg = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
                msg.header.stamp = stamp
                msg.header.frame_id = s['info'].header.frame_id
                s['info'].header.stamp = stamp
                s['img_pub'].publish(msg)
                s['info_pub'].publish(s['info'])
                if s['jpg_pub'].get_subscription_count() > 0:      # e.g. a bag recording
                    ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, int(self.jpeg_quality)])
                    if ok:
                        jpg = CompressedImage()
                        jpg.header = msg.header
                        jpg.format = 'jpeg'
                        jpg.data = array.array('B', buf.tobytes())
                        s['jpg_pub'].publish(jpg)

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
