#!/usr/bin/env python3
"""Corridor follower: keeps the robot centred between two walls using stereo depth.

Reads the point cloud from ugv_stereo (/points2), finds the floor and both walls,
and works out how far the robot is from the corridor centre and how far it is
turned from the corridor direction. From those it computes a steering command:

    angular = k_offset * offset + k_heading * heading     (rad/s, + = turn left)

It does NOT drive the car by itself. It publishes:
  /corridor/cmd_vel      geometry_msgs/Twist; all zero unless drive:=true
  /corridor/steering     std_msgs/Float32, steering from -1 (full right) to +1 (full left)
  /corridor/state        std_msgs/Float32MultiArray, see STATE_FIELDS
  /corridor/debug_image  sensor_msgs/Image, top-down view (when something subscribes)

If no valid estimate arrives for `timeout` seconds, it publishes zero speed and
zero steering.

  python3 corridor_follower.py --ros-args --params-file ../config/corridor_params.yaml
"""
import math
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Float32, Float32MultiArray

from corridor_geometry import Params, Steering, estimate
from corridor_view import draw

# Reliable, newest message only: best-effort delivery silently drops large
# point clouds (several MB), so the follower would receive nothing.
LATEST_RELIABLE = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)

STATE_FIELDS = ['valid', 'offset_m', 'heading_deg', 'left_wall_m', 'right_wall_m', 'width_m', 'angular_rad_s']
CONTROL_PARAMS = {'k_offset', 'k_heading', 'max_angular', 'smoothing', 'speed', 'drive'}


def cloud_to_xyz(msg):
    """sensor_msgs/PointCloud2 -> (N, 3) float array of x, y, z (NaNs kept)."""
    offsets = {f.name: f.offset for f in msg.fields}
    dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                      'offsets': [offsets['x'], offsets['y'], offsets['z']],
                      'itemsize': msg.point_step})
    if msg.is_bigendian:
        dtype = dtype.newbyteorder('>')
    arr = np.frombuffer(bytes(msg.data), dtype=dtype, count=msg.width * msg.height)
    return np.column_stack([arr['x'], arr['y'], arr['z']]).astype(np.float64)


class CorridorFollower(Node):
    def __init__(self):
        super().__init__('corridor_follower')
        g = lambda n, v: self.declare_parameter(n, v).value
        defaults = Params()
        self.prm = Params(**{k: type(v)(g(k, v)) for k, v in vars(defaults).items()})
        self.steering = Steering(g('k_offset', 1.0), g('k_heading', 1.5),
                                 g('max_angular', 1.0), g('smoothing', 0.5))
        self.speed = g('speed', 0.0)
        self.drive = g('drive', False)
        self.timeout = g('timeout', 0.5)
        cloud_topic = g('cloud_topic', '/points2')
        self.add_on_set_parameters_callback(self.on_params)

        self.width = None              # corridor width remembered from frames with both walls
        self.last_valid = 0.0
        self.bridge = CvBridge()
        self.rng = np.random.default_rng()

        self.cmd_pub = self.create_publisher(Twist, '/corridor/cmd_vel', 10)
        self.steer_pub = self.create_publisher(Float32, '/corridor/steering', 10)
        self.state_pub = self.create_publisher(Float32MultiArray, '/corridor/state', 10)
        self.debug_pub = self.create_publisher(Image, '/corridor/debug_image', 2)
        self.create_subscription(PointCloud2, cloud_topic, self.on_cloud, LATEST_RELIABLE)
        self.create_timer(0.1, self.watchdog)
        self.get_logger().info(
            f'corridor follower listening on {cloud_topic}; drive={self.drive}, speed={self.speed} m/s')

    def on_params(self, params):
        for p in params:
            if p.name in CONTROL_PARAMS:
                if p.name == 'speed':
                    self.speed = float(p.value)
                elif p.name == 'drive':
                    self.drive = bool(p.value)
                    self.get_logger().info(f'drive = {self.drive}')
                else:
                    setattr(self.steering, p.name, float(p.value))
            elif p.name == 'timeout':
                self.timeout = float(p.value)
            elif hasattr(self.prm, p.name):
                setattr(self.prm, p.name, type(getattr(self.prm, p.name))(p.value))
        return SetParametersResult(successful=True)

    def on_cloud(self, msg):
        t0 = time.monotonic()
        est = estimate(cloud_to_xyz(msg), self.prm, last_width=self.width, rng=self.rng)
        if est.width:
            self.width = est.width if self.width is None else 0.8 * self.width + 0.2 * est.width
        angular = self.steering.update(est)
        if est.valid:
            self.last_valid = time.monotonic()
            self.publish_command(angular)
        else:
            self.steering.reset()
            self.get_logger().warn(f'no corridor estimate: {est.note}', throttle_duration_sec=2.0)

        nan = float('nan')
        state = Float32MultiArray()
        state.data = [float(est.valid), float(est.offset) if est.valid else nan,
                      float(math.degrees(est.heading)) if est.valid else nan,
                      float(est.left.distance) if est.left else nan, float(est.right.distance) if est.right else nan,
                      float(est.width) if est.width else nan, float(angular) if angular is not None else nan]
        self.state_pub.publish(state)

        if self.debug_pub.get_subscription_count() > 0:
            img = self.bridge.cv2_to_imgmsg(draw(est, angular), 'bgr8')
            img.header = msg.header
            self.debug_pub.publish(img)

        if est.valid:
            self.get_logger().info(
                f'offset {est.offset:+.2f} m, heading {math.degrees(est.heading):+.1f} deg, '
                f'steer {angular:+.2f} rad/s ({(time.monotonic() - t0) * 1000:.0f} ms)',
                throttle_duration_sec=1.0)

    def publish_command(self, angular):
        cmd = Twist()
        if self.drive and angular is not None:
            cmd.linear.x = float(self.speed)
            cmd.angular.z = float(angular)
        self.cmd_pub.publish(cmd)
        steer = Float32()
        steer.data = float(angular / self.steering.max_angular) if angular is not None else 0.0
        self.steer_pub.publish(steer)

    def watchdog(self):
        if time.monotonic() - self.last_valid > self.timeout:
            self.cmd_pub.publish(Twist())          # all zero: stop and straighten
            stop = Float32()
            stop.data = 0.0
            self.steer_pub.publish(stop)


def main():
    rclpy.init()
    rclpy.spin(CorridorFollower())


if __name__ == '__main__':
    main()
