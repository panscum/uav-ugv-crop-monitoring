#!/usr/bin/env python3
"""Live angle between the two cameras, for lining them up on the mount.

Prints how far the right camera is turned relative to the left one (pitch,
yaw, roll) and which way to adjust it, about twice a second. Aim for all three
near 0: parallel cameras need the least rectification, so the depth image
keeps the most field of view. Recalibrate after adjusting.

Two ways to measure:
  board  - hold the calibration checkerboard ~0.5-1.5 m in front, seen by both
           cameras, and move it to a few positions: one position can be off by
           up to ~0.8 deg, the median of several is within ~0.3 deg. Used
           whenever it's found.
  scene  - otherwise, features matched in any textured scene. Less precise
           (a few tenths of a degree); keep the cameras still.

Only each lens's own values (focal length, distortion) are taken from the
calibration, and those don't change when a camera is turned on its mount, so
the measurement is valid even after the cameras have moved.

  # live, while stereo_capture.py is running
  python3 scripts/align_check.py
  python3 scripts/align_check.py --cols 6 --rows 9 --square 0.0211

  # offline, on saved raw image pairs
  python3 scripts/align_check.py --images left_000.png right_000.png
"""
import argparse
import os
import time
from collections import deque

import cv2
import numpy as np
import yaml

MIN_INLIERS = 40


def load_lens(path):
    """K and distortion from a camera_info yaml."""
    with open(path) as f:
        c = yaml.safe_load(f)
    return (np.array(c['camera_matrix']['data'], float).reshape(3, 3),
            np.array(c['distortion_coefficients']['data'], float).ravel(),
            (c['image_width'], c['image_height']))


def angles(R):
    """Right camera's orientation relative to the left, in degrees.

    R maps left-camera coordinates to right-camera coordinates (x_r = R x_l + t;
    x right, y down, z forward), as cv2.stereoCalibrate returns it.
    Returns pitch (+ = right camera points further down), yaw (+ = points further
    right) and roll (+ = turned clockwise, seen from behind the cameras).
    """
    rx, ry, rz = np.degrees(cv2.Rodrigues(R.T)[0].ravel())
    return dict(pitch=-rx, yaw=ry, roll=rz)


def advice(a, tol=0.3):
    """Plain-language adjustment for the right camera; below tol (about the
    measurement's accuracy) a direction counts as aligned."""
    out = []
    for key, pos, neg in (('pitch', 'tilt it up', 'tilt it down'),
                          ('yaw', 'turn it left', 'turn it right'),
                          ('roll', 'roll it anticlockwise', 'roll it clockwise')):
        if abs(a[key]) >= tol:
            out.append(f'{pos if a[key] > 0 else neg} {abs(a[key]):.1f} deg')
    return ', '.join(out) if out else 'aligned'


def pose_from_board(gl, gr, lens_l, lens_r, pattern, square):
    """Relative pose from a checkerboard seen by both cameras, or None."""
    obj = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    obj[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    poses = []
    first = None
    for g, (K, D, _) in ((gl, lens_l), (gr, lens_r)):
        ok, c = cv2.findChessboardCorners(g, pattern, flags)
        if not ok:
            return None
        c = cv2.cornerSubPix(g, c, (5, 5), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
        if first is None:
            first = c
        elif float(np.dot((c[-1] - c[0]).ravel(), (first[-1] - first[0]).ravel())) < 0:
            c = c[::-1].copy()                   # same corner order in both images
        ok, rv, tv = cv2.solvePnP(obj, c, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        poses.append((cv2.Rodrigues(rv)[0], tv.ravel()))
    (Rl, tl), (Rr, tr) = poses
    R = Rr @ Rl.T
    return dict(R=R, T=tr - R @ tl, mode='board')


def pose_from_scene(gl, gr, lens_l, lens_r):
    """Relative rotation from matched features (translation only as a direction), or None."""
    sift = cv2.SIFT_create(3000)
    kl, dl = sift.detectAndCompute(gl, None)
    kr, dr = sift.detectAndCompute(gr, None)
    if dl is None or dr is None or len(kl) < MIN_INLIERS or len(kr) < MIN_INLIERS:
        return None
    good = [m for m, n in (p for p in cv2.BFMatcher().knnMatch(dl, dr, k=2) if len(p) == 2)
            if m.distance < 0.7 * n.distance]
    if len(good) < MIN_INLIERS:
        return None
    pl = np.float32([kl[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
    pr = np.float32([kr[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
    nl = cv2.undistortPoints(pl, lens_l[0], lens_l[1]).reshape(-1, 2)
    nr = cv2.undistortPoints(pr, lens_r[0], lens_r[1]).reshape(-1, 2)
    f = (lens_l[0][0, 0] + lens_r[0][0, 0]) / 2
    E, mask = cv2.findEssentialMat(nl, nr, np.eye(3), method=cv2.RANSAC, prob=0.999, threshold=1.0 / f)
    if E is None or E.shape != (3, 3):
        return None
    n, R, t, mask = cv2.recoverPose(E, nl, nr, np.eye(3), mask=mask)
    if n < MIN_INLIERS:
        return None
    return dict(R=R, T=t.ravel(), mode='scene', inliers=int(n))


def measure(left, right, lens_l, lens_r, pattern, square):
    gl = left if left.ndim == 2 else cv2.cvtColor(left, cv2.COLOR_BGR2GRAY)
    gr = right if right.ndim == 2 else cv2.cvtColor(right, cv2.COLOR_BGR2GRAY)
    return pose_from_board(gl, gr, lens_l, lens_r, pattern, square) or pose_from_scene(gl, gr, lens_l, lens_r)


def describe(p, history):
    """One line for the terminal; history smooths the last few readings."""
    a = angles(p['R'])
    history.append(a)
    avg = {k: float(np.median([h[k] for h in history])) for k in a}
    jitter = max(float(np.std([h[k] for h in history])) for k in a) if len(history) > 2 else 0.0
    if p['mode'] == 'board':
        t = p['T'] * 1000
        extra = f'baseline {np.linalg.norm(t):.0f} mm, forward offset {t[2]:+.0f} mm'
    else:
        extra = f'{p["inliers"]} matches'
    return (f'[{p["mode"]:5s}, {len(history):2d} readings] pitch {avg["pitch"]:+5.2f}  yaw {avg["yaw"]:+5.2f}  roll {avg["roll"]:+5.2f} deg'
            f'  (jitter {jitter:.2f})  {extra}\n         right camera: {advice(avg)}')


def run_live(lens_l, lens_r, pattern, square, every):
    import message_filters
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    rclpy.init()
    node = Node('align_check')
    bridge = CvBridge()
    latest = {}
    subs = [message_filters.Subscriber(node, Image, f'/stereo_sync/{s}/image_raw') for s in ('left', 'right')]
    sync = message_filters.TimeSynchronizer(subs, 5)
    sync.registerCallback(lambda l, r: latest.__setitem__('pair', (l, r)))
    history = deque(maxlen=15)                  # median of the last ~7 s
    print('Measuring; adjust the RIGHT camera until pitch, yaw and roll are near 0. Ctrl-C to stop.\n'
          'With the board, move it to a few positions. After each adjustment, wait for the\n'
          'readings to refill (15) before trusting the numbers.')
    last = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if 'pair' not in latest or time.monotonic() - last < every:
                continue
            last = time.monotonic()
            l, r = latest.pop('pair')
            p = measure(bridge.imgmsg_to_cv2(l, 'bgr8'), bridge.imgmsg_to_cv2(r, 'bgr8'),
                        lens_l, lens_r, pattern, square)
            if p is None:
                print('  no board and not enough texture: show the board to both cameras, '
                      'or point them at a detailed scene', flush=True)
                history.clear()
            else:
                print(describe(p, history), flush=True)
    except KeyboardInterrupt:
        pass


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--calib-dir', default=os.path.expanduser('~/.ros/camera_info'),
                    help='folder with left.yaml and right.yaml (only the lens values are used)')
    ap.add_argument('--cols', type=int, default=6)
    ap.add_argument('--rows', type=int, default=9)
    ap.add_argument('--square', type=float, default=0.021, help='square size in metres')
    ap.add_argument('--every', type=float, default=0.5, help='live: seconds between readings')
    ap.add_argument('--images', nargs='+', metavar='PNG', help='offline: left/right files in pairs')
    a = ap.parse_args()
    try:
        lens_l = load_lens(os.path.join(a.calib_dir, 'left.yaml'))
        lens_r = load_lens(os.path.join(a.calib_dir, 'right.yaml'))
    except FileNotFoundError as e:
        raise SystemExit(f'no calibration: {e.filename} (the lens values are needed)')
    pattern = (a.cols, a.rows)
    if a.images:
        if len(a.images) % 2:
            raise SystemExit('--images needs left/right files in pairs')
        history = deque(maxlen=1)
        for i in range(0, len(a.images), 2):
            l, r = cv2.imread(a.images[i]), cv2.imread(a.images[i + 1])
            if l is None or r is None:
                raise SystemExit(f'could not read {a.images[i]} or {a.images[i + 1]}')
            p = measure(l, r, lens_l, lens_r, pattern, a.square)
            print(os.path.basename(a.images[i]), describe(p, history) if p else 'no board, not enough texture')
    else:
        run_live(lens_l, lens_r, pattern, a.square, a.every)


if __name__ == '__main__':
    main()
