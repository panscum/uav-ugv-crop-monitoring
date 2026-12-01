#!/usr/bin/env python3
"""UGV odometry from the RealSense: depth + colour optical flow on the ground, turns from the gyro.

Subscribes to the same RealSense topics as the furrow follower (row_fusion.py) and publishes
how the robot moved between frames. Never drives the car.

  python3 scripts/ground_odometry.py --ros-args -p camera_height:=0.17 -p camera_x:=0.20

Publishes /ugv/odom (std_msgs/Float64MultiArray), one per camera frame:
  [stamp_s, valid, dx_m, dy_m, dyaw_rad, inliers, total_x_m, total_y_m, total_yaw_rad, distance_m]
  dx, dy: where the robot is now, seen from where it was at the previous message (x forward,
  y left); dyaw + = turned left. total_*: added up since the node started (for viewing).
Logs a line about once a second. Started by launch/field_nav.launch.py.
"""
import math
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from realsense2_camera_msgs.msg import Extrinsics
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import Float64MultiArray

from ground_odometry_core import GroundOdometry, OdomParams, Track

LATEST = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
PAIR_S = 0.05


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class OdomNode(Node):
    def __init__(self):
        super().__init__('ground_odometry')
        prm = OdomParams()
        for k, v in vars(prm).items():
            setattr(prm, k, type(v)(self.declare_parameter(k, v).value))
        self.odo = GroundOdometry(prm)
        self.track = Track()
        self.bridge = CvBridge()
        self.colours, self.depth, self.last_imu = [], None, None
        base = '/camera/camera'
        self.create_subscription(Image, base + '/depth/image_rect_raw', self.on_depth, LATEST)
        self.create_subscription(Image, base + '/color/image_raw', self.on_colour, LATEST)
        self.create_subscription(CameraInfo, base + '/depth/camera_info', lambda m: self.on_info('Kd', m), LATEST)
        self.create_subscription(CameraInfo, base + '/color/camera_info', lambda m: self.on_info('Kc', m), LATEST)
        self.create_subscription(Extrinsics, base + '/extrinsics/depth_to_color', self.on_extrinsics, LATCHED)
        self.create_subscription(Imu, base + '/imu', self.on_imu, qos_profile_sensor_data)
        self.pub = self.create_publisher(Float64MultiArray, '/ugv/odom', 10)
        self.n = self.n_ok = 0
        self.last_log = 0.0
        self.get_logger().info('ground odometry waiting for depth, colour, extrinsics and IMU')

    def on_info(self, name, m):
        setattr(self.odo, name, np.array(m.k).reshape(3, 3))

    def on_extrinsics(self, m):
        self.odo.R = np.array(m.rotation).reshape(3, 3, order='F')
        self.odo.t = np.array(m.translation)

    def on_imu(self, m):
        t = stamp(m)
        dt = 0.005 if self.last_imu is None else min(max(t - self.last_imu, 0.0), 0.05)
        self.last_imu = t
        a, w = m.linear_acceleration, m.angular_velocity
        self.odo.on_accel((a.x, a.y, a.z), dt)
        self.odo.on_gyro(t, (w.x, w.y, w.z))

    def on_colour(self, m):
        self.colours = (self.colours + [m])[-4:]

    def on_depth(self, m):
        self.depth = m

    def step(self):
        if self.depth is None or not self.colours:
            return
        c = min(self.colours, key=lambda x: abs(stamp(x) - stamp(self.depth)))
        if abs(stamp(c) - stamp(self.depth)) > PAIR_S:
            return
        d, self.depth = self.depth, None
        if not self.odo.ready():
            missing = [n for n in ('Kd', 'Kc', 'R', 'up') if getattr(self.odo, n) is None]
            self.get_logger().warn(f'waiting for {missing}', throttle_duration_sec=3.0)
            return
        t0 = time.monotonic()
        try:
            s = self.odo.process(self.bridge.imgmsg_to_cv2(d, 'passthrough'),
                                 self.bridge.imgmsg_to_cv2(c, 'rgb8'), stamp(d))
        except Exception as e:                     # keep running; the driver stops if this goes quiet
            self.get_logger().error(f'frame failed: {type(e).__name__}: {e}', throttle_duration_sec=2.0)
            return
        self.track.add(s)
        tr = self.track
        self.pub.publish(Float64MultiArray(data=[
            s.t1, float(s.valid), s.dx, s.dy, s.dyaw, float(s.inliers), tr.x, tr.y, tr.yaw, tr.distance]))
        self.n += 1
        self.n_ok += s.valid
        now = time.monotonic()
        if now - self.last_log > 1.0:
            self.last_log = now
            speed = math.hypot(s.dx, s.dy) / max(s.t1 - s.t0, 1e-3) if s.valid else float('nan')
            self.get_logger().info(
                f'{"ok" if s.valid else s.note}: speed {speed:.2f} m/s, {s.inliers}/{s.tracked} corners | '
                f'path {tr.distance:.2f} m, at x {tr.x:+.2f} y {tr.y:+.2f} m, turned {math.degrees(tr.yaw):+.0f} deg | '
                f'{100 * self.n_ok / max(self.n, 1):.0f}% frames ok ({1000 * (now - t0):.0f} ms)')


def main():
    rclpy.init()
    node = OdomNode()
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
