#!/usr/bin/env python3
"""Run the ground odometry on a RealSense recording, exactly as it runs live.

  python3 scripts/replay_odometry.py ~/bags/stereo_...                 # distance, end point
  python3 scripts/replay_odometry.py ~/bags/stereo_... --plot path.png # and a top-down path

Record with ugv_stereo/scripts/record.sh while row_follow.launch.py follower:=field (or
field_nav.launch.py) is running, and push or drive the robot a MEASURED distance (e.g. 10 m
along a tape): the printed distance should match it within a few percent.
"""
import argparse
import math
import os
import sys

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ground_odometry_core import GroundOdometry, OdomParams, Track   # noqa: E402

BASE = '/camera/camera'


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--camera-height', type=float, default=0.17)
    ap.add_argument('--camera-x', type=float, default=0.20)
    ap.add_argument('--plot', help='write a top-down picture of the path here (PNG)')
    a = ap.parse_args()
    odo = GroundOdometry(OdomParams(camera_height=a.camera_height, camera_x=a.camera_x))
    tr = Track()
    r = SequentialReader()
    r.open(StorageOptions(uri=a.bag, storage_id='sqlite3'), ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [BASE + '/depth/image_rect_raw/compressedDepth', BASE + '/color/image_raw/compressed', BASE + '/depth/camera_info',
            BASE + '/color/camera_info', BASE + '/extrinsics/depth_to_color', BASE + '/imu']
    missing = [t for t in want if t not in types]
    if missing:
        raise SystemExit(f'not in this recording: {missing} (record while the field launch is running)')
    imu = None
    colours, depths = [], []
    path, notes = [], {}
    n = n_ok = 0

    def step():
        nonlocal n, n_ok
        d, dt = depths.pop(0)
        c = min(colours, key=lambda x: abs(x[1] - dt), default=None)
        if c is None or abs(c[1] - dt) > 0.05 or not odo.ready():
            return
        dm = cv2.imdecode(np.frombuffer(d[12:], np.uint8), cv2.IMREAD_UNCHANGED)
        im = cv2.imdecode(np.frombuffer(c[0], np.uint8), cv2.IMREAD_COLOR)
        s = odo.process(dm, im[..., ::-1].copy(), dt)
        n += 1
        n_ok += s.valid
        if not s.valid:
            key = s.note.split('(')[0].strip()
            notes[key] = notes.get(key, 0) + 1
        tr.add(s)
        path.append((tr.x, tr.y))
    while r.has_next():
        t, data, _ = r.read_next()
        if t not in want:
            continue
        m = deserialize_message(data, get_message(types[t]))
        if t.endswith('/imu'):
            ts = stamp(m)
            x, w = m.linear_acceleration, m.angular_velocity
            odo.on_accel((x.x, x.y, x.z), 0.005 if imu is None else min(max(ts - imu, 0), 0.05))
            odo.on_gyro(ts, (w.x, w.y, w.z))
            imu = ts
        elif t.endswith('depth/camera_info'):
            odo.Kd = np.array(m.k).reshape(3, 3)
        elif t.endswith('color/camera_info'):
            odo.Kc = np.array(m.k).reshape(3, 3)
        elif t.endswith('depth_to_color'):
            odo.R, odo.t = np.array(m.rotation).reshape(3, 3, order='F'), np.array(m.translation)
        elif t.endswith('compressedDepth'):
            depths.append((bytes(m.data), stamp(m)))
            while len(depths) > 3:
                step()
        else:
            colours = (colours + [(bytes(m.data), stamp(m))])[-12:]
    while depths:
        step()
    if not n:
        raise SystemExit('no frames with depth, colour, extrinsics and IMU')
    print(f'{n} frames, {100 * n_ok / n:.0f}% gave a movement')
    if notes:
        print('why not:', dict(sorted(notes.items(), key=lambda kv: -kv[1])[:5]))
    print(f'path length {tr.distance:.2f} m; end point {tr.x:+.2f} m forward, {tr.y:+.2f} m left of the start; '
          f'turned {math.degrees(tr.yaw):+.0f} deg')
    if a.plot and path:
        p = np.array(path)
        lo, hi = p.min(0) - 0.5, p.max(0) + 0.5
        s = 600 / max(hi - lo)
        img = np.full((620, 620, 3), 255, np.uint8)
        pts = [(int(10 + (y - lo[1]) * s), int(610 - (x - lo[0]) * s)) for x, y in p]   # forward up, left left
        pts = [(620 - u, v) for u, v in pts]
        for i in range(1, len(pts)):
            cv2.line(img, pts[i - 1], pts[i], (200, 80, 0), 2)
        cv2.circle(img, pts[0], 6, (0, 160, 0), -1)
        cv2.circle(img, pts[-1], 6, (0, 0, 220), -1)
        cv2.putText(img, f'{tr.distance:.2f} m (green = start, red = end), 1 m = {s:.0f} px', (10, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
        cv2.imwrite(a.plot, img)
        print('path picture:', a.plot)


if __name__ == '__main__':
    main()
