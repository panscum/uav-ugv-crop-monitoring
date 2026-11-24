#!/usr/bin/env python3
"""Check that the installed stereo calibration still fits the cameras.

After rectification, a point seen by both cameras must land on the same image
row in the left and right images. This tool matches features between the two
raw images, rectifies them with the calibration in use and measures how far
apart the rows are. If the cameras have moved since calibrating (bumped,
remounted, a loose screw), the rows drift apart and the matcher fails, which
shows up as a sparse, noisy point cloud.

  # live, while stereo_capture.py is running (point the cameras at a textured scene)
  python3 scripts/rect_check.py

  # offline, on saved raw image pairs
  python3 scripts/rect_check.py --images left_000.png right_000.png

Exit code: 0 = PASS, 1 = WARN, 2 = FAIL (or no usable frames).
Needs OpenCV with SIFT (4.4+); ROS is only needed for the live mode.
"""
import argparse
import os
import sys

import cv2
import numpy as np
import yaml

PASS_PX = 1.0      # median row offset below this: calibration fits
FAIL_PX = 3.0      # above this: recalibrate
MIN_MATCHES = 30


def load_calib(path):
    """K, D, R, P from a camera_info yaml written by calib_compute.py."""
    with open(path) as f:
        c = yaml.safe_load(f)
    g = lambda k, shape: np.array(c[k]['data'], float).reshape(shape)
    return dict(size=(c['image_width'], c['image_height']),
                K=g('camera_matrix', (3, 3)), D=g('distortion_coefficients', (1, -1)),
                R=g('rectification_matrix', (3, 3)), P=g('projection_matrix', (3, 4)))


def match_features(left, right, max_features=4000, ratio=0.7):
    """Matched pixel positions (N x 2 each) between two grey images."""
    sift = cv2.SIFT_create(max_features)
    kl, dl = sift.detectAndCompute(left, None)
    kr, dr = sift.detectAndCompute(right, None)
    if dl is None or dr is None or len(kl) < 2 or len(kr) < 2:
        return np.empty((0, 2), np.float32), np.empty((0, 2), np.float32)
    good = [m for m, n in (p for p in cv2.BFMatcher().knnMatch(dl, dr, k=2) if len(p) == 2)
            if m.distance < ratio * n.distance]
    pl = np.float32([kl[m.queryIdx].pt for m in good]).reshape(-1, 2)
    pr = np.float32([kr[m.trainIdx].pt for m in good]).reshape(-1, 2)
    return pl, pr


def rectify_points(pts, cam):
    return cv2.undistortPoints(pts.reshape(-1, 1, 2), cam['K'], cam['D'],
                               R=cam['R'], P=cam['P']).reshape(-1, 2)


def check_pair(left, right, calib_l, calib_r):
    """Measure the rectified row offset for one raw image pair.

    Returns a dict with the median offset dy (left row minus right row, px),
    its spread, the change in dy across the image width (a sign of roll), the
    pitch error it corresponds to, and the number of matches used.
    """
    gl = left if left.ndim == 2 else cv2.cvtColor(left, cv2.COLOR_BGR2GRAY)
    gr = right if right.ndim == 2 else cv2.cvtColor(right, cv2.COLOR_BGR2GRAY)
    pl, pr = match_features(gl, gr)
    if len(pl) < MIN_MATCHES:
        return dict(matches=len(pl), dy=None)
    ul, ur = rectify_points(pl, calib_l), rectify_points(pr, calib_r)
    dy = ul[:, 1] - ur[:, 1]
    dx = ul[:, 0] - ur[:, 0]
    # Wrong matches are spread at random; real ones cluster at the true offset.
    keep = (dx > 0) & (np.abs(dy - np.median(dy)) < 10)
    if keep.sum() < MIN_MATCHES:
        return dict(matches=int(keep.sum()), dy=None)
    dy, x = dy[keep], ul[keep, 0]
    slope = np.polyfit(x, dy, 1)[0] if np.ptp(x) > 100 else 0.0
    f = calib_l['P'][0, 0]
    med = float(np.median(dy))
    return dict(matches=int(keep.sum()), dy=med, spread=float(np.std(dy)),
                roll_px=float(slope * calib_l['size'][0]),
                pitch_deg=float(np.degrees(np.arctan2(med, f))))


def verdict(dy):
    if dy is None:
        return 'FAIL'
    a = abs(dy)
    return 'PASS' if a < PASS_PX else 'WARN' if a < FAIL_PX else 'FAIL'


def report(results):
    """Print per-pair results and an overall verdict; return the exit code."""
    usable = [r for r in results if r['dy'] is not None]
    for i, r in enumerate(results):
        if r['dy'] is None:
            print(f'  pair {i}: only {r["matches"]} matches; point the cameras at a textured scene')
        else:
            print(f'  pair {i}: row offset {r["dy"]:+6.2f} px (spread {r["spread"]:.2f}, '
                  f'across width {r["roll_px"]:+.1f} px, {r["matches"]} matches)')
    if not usable:
        print('\nFAIL: no pair had enough matches to judge.')
        return 2
    dy = float(np.median([r['dy'] for r in usable]))
    roll = float(np.median([r['roll_px'] for r in usable]))
    pitch = float(np.median([r['pitch_deg'] for r in usable]))
    v = verdict(dy)
    print(f'\nRectified row offset: {dy:+.2f} px (target < {PASS_PX:.0f} px, recalibrate above '
          f'{FAIL_PX:.0f} px)')
    print(f'Change across the width: {roll:+.1f} px')
    if v == 'PASS':
        print('PASS: the calibration fits the cameras.')
    else:
        print(f'{v}: rows are {abs(dy):.1f} px apart, about {abs(pitch):.1f} deg of relative '
              'pitch' + (f' and {abs(roll):.1f} px of roll' if abs(roll) > 5 else '') + '.')
        print('  The cameras have probably moved since calibrating (or the wrong calibration is '
              'loaded).')
        print('  Tighten the mount, then recalibrate (README: Calibration).')
    return {'PASS': 0, 'WARN': 1, 'FAIL': 2}[v]


def grab_live(n, timeout):
    """Collect n synchronized raw pairs from stereo_capture.py."""
    import message_filters
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    rclpy.init()
    node = Node('rect_check')
    bridge = CvBridge()
    pairs = []
    subs = [message_filters.Subscriber(node, Image, f'/stereo_sync/{s}/image_raw')
            for s in ('left', 'right')]
    sync = message_filters.TimeSynchronizer(subs, 5)
    # take every 5th pair so the frames aren't all the same
    count = [0]

    def cb(lm, rm):
        count[0] += 1
        if count[0] % 5 == 0 and len(pairs) < n:
            pairs.append((bridge.imgmsg_to_cv2(lm, 'bgr8'), bridge.imgmsg_to_cv2(rm, 'bgr8')))
    sync.registerCallback(cb)
    deadline = node.get_clock().now().nanoseconds + timeout * 1e9
    while rclpy.ok() and len(pairs) < n and node.get_clock().now().nanoseconds < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return pairs


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--calib-dir', default=os.path.expanduser('~/.ros/camera_info'),
                    help='folder with left.yaml and right.yaml (default: the installed calibration)')
    ap.add_argument('--images', nargs='+', metavar='PNG',
                    help='offline: left/right raw image files, in pairs (left1 right1 left2 right2 ...)')
    ap.add_argument('--pairs', type=int, default=5, help='live: number of pairs to check')
    ap.add_argument('--timeout', type=float, default=20.0, help='live: seconds to wait for frames')
    a = ap.parse_args()

    try:
        cl = load_calib(os.path.join(a.calib_dir, 'left.yaml'))
        cr = load_calib(os.path.join(a.calib_dir, 'right.yaml'))
    except FileNotFoundError as e:
        raise SystemExit(f'no calibration: {e.filename}')

    if a.images:
        if len(a.images) % 2:
            raise SystemExit('--images needs left/right files in pairs')
        pairs = [(cv2.imread(a.images[i]), cv2.imread(a.images[i + 1]))
                 for i in range(0, len(a.images), 2)]
        if any(l is None or r is None for l, r in pairs):
            raise SystemExit('could not read one of the --images files')
    else:
        pairs = grab_live(a.pairs, a.timeout)
        if not pairs:
            raise SystemExit('no frames from /stereo_sync/*/image_raw: is stereo_capture.py running?')

    for l, r in pairs:
        if (l.shape[1], l.shape[0]) != cl['size'] or (r.shape[1], r.shape[0]) != cr['size']:
            raise SystemExit(f'images are {l.shape[1]}x{l.shape[0]} but the calibration is for '
                             f'{cl["size"][0]}x{cl["size"][1]}: recalibrate at this resolution')

    print(f'Calibration: {a.calib_dir}   pairs: {len(pairs)}')
    sys.exit(report([check_pair(l, r, cl, cr) for l, r in pairs]))


if __name__ == '__main__':
    main()
