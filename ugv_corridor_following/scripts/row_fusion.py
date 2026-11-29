#!/usr/bin/env python3
"""Furrow follower for straw-filled rows: depth and colour together (row_fusion_core.py).

Subscribes to the RealSense depth image, colour image, their camera_info, the extrinsics and
the IMU; publishes the same /corridor/state and /corridor/debug_image as corridor_follower.py,
so row_drive.py works with either. Never drives the car.
  python3 scripts/row_fusion.py --ros-args --params-file config/field_params.yaml
Any setting can be changed live: ros2 param set /row_fusion green_split 0.08
"""
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data)
from realsense2_camera_msgs.msg import Extrinsics
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import Float32MultiArray

from row_fusion_core import Engine, FusionParams, draw

LATEST = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
PAIR_S = 0.05                                      # depth and colour taken at most this far apart


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class RowFusion(Node):
    def __init__(self):
        super().__init__('row_fusion')
        prm = FusionParams()
        for k, v in vars(prm).items():
            setattr(prm, k, type(v)(self.declare_parameter(k, v).value))
        self.engine = Engine(prm, smoothing=self.declare_parameter('smoothing', 0.4).value)
        self.add_on_set_parameters_callback(self.on_params)
        self.bridge = CvBridge()
        self.colours, self.depth, self.last_imu = [], None, None
        base = '/camera/camera'
        self.create_subscription(Image, base + '/depth/image_rect_raw', self.on_depth, LATEST)
        self.create_subscription(Image, base + '/color/image_raw', self.on_colour, LATEST)
        self.create_subscription(CameraInfo, base + '/depth/camera_info', lambda m: self.on_info('Kd', m), LATEST)
        self.create_subscription(CameraInfo, base + '/color/camera_info', lambda m: self.on_info('Kc', m), LATEST)
        self.create_subscription(Extrinsics, base + '/extrinsics/depth_to_color', self.on_extrinsics, LATCHED)
        self.create_subscription(Imu, base + '/imu', self.on_imu, qos_profile_sensor_data)
        self.state_pub = self.create_publisher(Float32MultiArray, '/corridor/state', 10)
        self.debug_pub = self.create_publisher(Image, '/corridor/debug_image', 2)
        self.n, self.times = 0, []
        self.get_logger().info('row fusion waiting for depth, colour, extrinsics and IMU')

    def on_params(self, params):
        for p in params:
            if hasattr(self.engine.prm, p.name):
                setattr(self.engine.prm, p.name, type(getattr(self.engine.prm, p.name))(p.value))
            elif p.name == 'smoothing':
                self.engine.smoothing = float(p.value)
        return SetParametersResult(successful=True)

    def on_info(self, name, m):
        setattr(self.engine, name, np.array(m.k).reshape(3, 3))

    def on_extrinsics(self, m):
        self.engine.R = np.array(m.rotation).reshape(3, 3, order='F')      # column-major
        self.engine.t = np.array(m.translation)

    def on_imu(self, m):
        t = stamp(m)
        dt = 0.005 if self.last_imu is None else min(max(t - self.last_imu, 0.0), 0.05)
        self.last_imu = t
        a = m.linear_acceleration
        self.engine.on_accel((a.x, a.y, a.z), dt)

    def on_colour(self, m):
        self.colours = (self.colours + [m])[-4:]

    def on_depth(self, m):
        self.depth = m

    def step(self):
        """Process the newest depth frame once its colour image is here. Called between messages, in
        the same thread: a second thread made Python fight over the interpreter (1.3 Hz instead of 15)."""
        if self.depth is None or not self.colours:
            return
        c = min(self.colours, key=lambda x: abs(stamp(x) - stamp(self.depth)))
        if abs(stamp(c) - stamp(self.depth)) > PAIR_S:
            return
        d, self.depth = self.depth, None
        if not self.engine.ready():
            missing = [n for n in ('Kd', 'Kc', 'R', 'up') if getattr(self.engine, n) is None]
            self.get_logger().warn(f'waiting for {missing} (IMU, camera_info or extrinsics)', throttle_duration_sec=3.0)
            return
        try:
            self.process(d, c)
        except Exception as e:                     # keep running; the driver stops if this goes quiet
            self.get_logger().error(f'frame failed: {type(e).__name__}: {e}', throttle_duration_sec=2.0)

    def process(self, d, c):
        t0 = time.monotonic()
        r = self.engine.process(self.bridge.imgmsg_to_cv2(d, 'passthrough'), self.bridge.imgmsg_to_cv2(c, 'rgb8'), stamp(d))
        nan = float('nan')
        ok = r.valid
        deg = float(np.degrees(r.heading))
        self.state_pub.publish(Float32MultiArray(data=[
            float(ok), r.offset if ok else nan, deg if ok else nan, r.left if ok else nan, r.right if ok else nan,
            r.width if ok else nan, 0.7 * r.offset + 1.5 * r.heading if ok else nan]))
        ms = 1000 * (time.monotonic() - t0)
        if ok:
            self.get_logger().info(f'{r.source}: offset {r.offset:+.2f} m, heading {deg:+.1f} deg, width {r.width:.2f} m, '
                                   f'contrast {r.contrast:.2f} ({ms:.0f} ms)', throttle_duration_sec=1.0)
        else:
            self.get_logger().warn(f'no furrow: {r.note} ({ms:.0f} ms)', throttle_duration_sec=1.0)
        self.n += 1
        if self.debug_pub.get_subscription_count() and self.n % 3 == 0:
            img = self.bridge.cv2_to_imgmsg(draw(r, self.engine.prm), 'bgr8')
            img.header = d.header
            self.debug_pub.publish(img)


def main():
    rclpy.init()
    node = RowFusion()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
            node.step()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
