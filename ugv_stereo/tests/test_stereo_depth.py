#!/usr/bin/env python3
"""Check stereo_depth_ops.py on rendered images with a known geometry.

Renders a textured wall 1.5 m ahead and a box 0.9 m ahead into two virtual
cameras with a small rotation and lens distortion, calibrated exactly. The
rectified disparity must give those depths, the 3-way mode must agree with the
single-threaded SGBM modes, and points must land where the geometry says.
No ROS or cameras needed.
  python3 tests/test_stereo_depth.py
"""
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from stereo_depth_ops import Matcher, Rectifier, disparity_to_xyz, pack_cloud  # noqa: E402

SIZE = (640, 480)
KL = np.array([[620, 0, 322], [0, 618, 238], [0, 0, 1.]])
KR = np.array([[630, 0, 315], [0, 628, 245], [0, 0, 1.]])
DL = np.array([0.08, -0.19, 0, 0, 0])
DR = np.array([0.02, -0.18, 0, 0, 0])
R_LR = cv2.Rodrigues(np.array([0.01, -0.02, 0.005]))[0]
T_LR = np.array([-0.10, 0.0, 0.0])
WALL, BOX = 1.5, 0.9


def calibration():
    R1, R2, P1, P2, *_ = cv2.stereoRectify(KL, DL, KR, DR, SIZE, R_LR, T_LR,
                                           flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    cam = lambda K, D, R, P: dict(size=SIZE, K=K, D=D, R=R, P=P)
    return cam(KL, DL, R1, P1), cam(KR, DR, R2, P2)


def render():
    """Ray-trace each pixel of each raw (distorted) camera onto the wall and the box."""
    rng = np.random.default_rng(5)
    tex = cv2.GaussianBlur(rng.integers(0, 256, (1200, 1600), dtype=np.uint8), (5, 5), 0)
    tex = cv2.normalize(tex, None, 0, 255, cv2.NORM_MINMAX)
    a = 0.002                                                # metres per texture pixel
    u, v = np.meshgrid(np.arange(SIZE[0], dtype=np.float64), np.arange(SIZE[1], dtype=np.float64))
    out = []
    for K, D, R, t in ((KL, DL, np.eye(3), np.zeros(3)), (KR, DR, R_LR, T_LR)):
        # pixel -> ray in this camera -> ray in the left camera frame
        n = cv2.undistortPoints(np.dstack([u, v]).reshape(-1, 1, 2), K, D).reshape(-1, 2)
        rays = np.column_stack([n, np.ones(len(n))]) @ R      # R^T applied to each row
        origin = -R.T @ t
        s_wall = (WALL - origin[2]) / rays[:, 2]
        hit = origin + rays * s_wall[:, None]
        s_box = (BOX - origin[2]) / rays[:, 2]
        hb = origin + rays * s_box[:, None]
        in_box = (np.abs(hb[:, 0] - 0.10) < 0.15) & (np.abs(hb[:, 1]) < 0.12)
        hit[in_box] = hb[in_box]
        mx = (hit[:, 0] / a + 800).astype(np.float32).reshape(SIZE[1], SIZE[0])
        my = (hit[:, 1] / a + 600).astype(np.float32).reshape(SIZE[1], SIZE[0])
        out.append(cv2.remap(tex, mx, my, cv2.INTER_LINEAR, borderValue=128))
    return out


def main():
    cl, cr = calibration()
    rect = Rectifier(cl, cr)
    assert abs(rect.baseline - 0.10) < 1e-6, rect.baseline
    left_raw, right_raw = render()
    left, right = rect.rectify(left_raw, 'left'), rect.rectify(right_raw, 'right')

    results = {}
    for mode in ('3way', 'sgbm', 'hh'):
        m = Matcher(mode=mode)
        m.compute(left, right)
        t = time.perf_counter()
        results[mode] = m.compute(left, right)
        print(f'{mode:5s} {1000 * (time.perf_counter() - t):6.1f} ms')

    disp = results['3way']
    xyz = disparity_to_xyz(disp, rect)
    z = xyz[..., 2]
    valid = np.isfinite(z)
    usable = valid[:, 128:].mean()
    print(f'usable pixels with depth: {usable * 100:.1f}%')
    assert usable > 0.85, usable

    # the box: pixels whose point lies inside it laterally
    x, y = xyz[..., 0], xyz[..., 1]
    box = valid & (np.abs(x - 0.10) < 0.12) & (np.abs(y) < 0.09) & (z < 1.2)
    wall = valid & (z > 1.2)
    zb, zw = np.median(z[box]), np.median(z[wall])
    print(f'box depth {zb:.3f} m (true {BOX}), wall depth {zw:.3f} m (true {WALL})')
    assert abs(zb - BOX) < 0.01 and abs(zw - WALL) < 0.02, (zb, zw)
    assert np.percentile(np.abs(z[wall] - WALL), 90) < 0.05

    # the multithreaded mode must agree with the single-threaded ones
    for mode in ('sgbm', 'hh'):
        both = (disp > 0) & (results[mode] > 0)
        agree = np.mean(np.abs(disp[both] - results[mode][both]) < 1.0)
        print(f'3way agrees with {mode} on {agree * 100:.1f}% of pixels')
        assert agree > 0.95, (mode, agree)

    # disparities pinned at the top of the range are dropped
    m = Matcher(disparity_range=32)          # wall at 1.5 m needs ~41 px: beyond this range
    d32 = m.compute(left, right)
    assert not np.any(d32 >= 32 - 1.5), d32.max()

    # packed colour round-trips
    cloud = pack_cloud(xyz, cv2.cvtColor(left, cv2.COLOR_GRAY2BGR))
    rgb = cloud['rgb'].view(np.uint32)
    assert np.array_equal(rgb & 0xFF, left.astype(np.uint32)), 'blue channel'
    assert cloud.dtype.itemsize == 16 and cloud.shape == (480, 640)
    print('OK: rectified depth matches the geometry; 3-way agrees with the slower SGBM modes')


if __name__ == '__main__':
    main()
