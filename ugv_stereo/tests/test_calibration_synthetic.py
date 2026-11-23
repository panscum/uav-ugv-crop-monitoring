#!/usr/bin/env python3
"""Check calib_compute.py against rendered images with a known camera geometry.

Renders a 6x9 checkerboard into two virtual cameras 104 mm apart with a small
known rotation, runs the calibration, and checks the recovered baseline and
rotation. Needs only numpy and OpenCV (no ROS, no cameras).
  python3 tests/test_calibration_synthetic.py
"""
import os
import re
import subprocess
import sys
import tempfile

import cv2
import numpy as np

COLS, ROWS, SQ = 6, 9, 0.021
TRUE_BASELINE = 0.104
TRUE_ROT = np.array([0.01, -0.02, 0.005])   # rad, ~1.31 deg


def render(out_dir, n=60, seed=1):
    rng = np.random.default_rng(seed)
    px, m = 40, 40
    W, H = (COLS + 1) * px + 2 * m, (ROWS + 1) * px + 2 * m
    tex = np.full((H, W), 255, np.uint8)
    for j in range(ROWS + 1):
        for i in range(COLS + 1):
            if (i + j) % 2 == 0:
                tex[m + j * px:m + (j + 1) * px, m + i * px:m + (i + 1) * px] = 0
    # texture pixel -> board metres; first inner corner at texture (m+px, m+px)
    S = np.array([[SQ / px, 0, -(m + px) * SQ / px], [0, SQ / px, -(m + px) * SQ / px], [0, 0, 1]])
    KL = np.array([[620, 0, 320], [0, 620, 240], [0, 0, 1.]])
    KR = np.array([[630, 0, 315], [0, 630, 245], [0, 0, 1.]])
    R_lr = cv2.Rodrigues(TRUE_ROT)[0]
    T_lr = np.array([-TRUE_BASELINE, 0.0, 0.0])
    for k in range(n):
        rvec = rng.uniform(-0.6, 0.6, 3)
        rvec[2] = rng.uniform(-0.3, 0.3)
        Rb = cv2.Rodrigues(rvec)[0]
        z = rng.uniform(0.3, 0.8)
        t = np.array([rng.uniform(-0.15, 0.15) * z / 0.5, rng.uniform(-0.1, 0.1) * z / 0.5, z]) \
            - Rb @ np.array([COLS * SQ / 2, ROWS * SQ / 2, 0])
        for side, (K, R, T) in {'left': (KL, Rb, t), 'right': (KR, R_lr @ Rb, R_lr @ t + T_lr)}.items():
            Hm = K @ np.column_stack([R[:, 0], R[:, 1], T]) @ S
            img = cv2.warpPerspective(tex, Hm, (640, 480), borderValue=128)
            cv2.imwrite(os.path.join(out_dir, f'{side}_{k:03d}.png'), cv2.GaussianBlur(img, (3, 3), 0))


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    script = os.path.join(here, '..', 'scripts', 'calib_compute.py')
    with tempfile.TemporaryDirectory() as d:
        render(d)
        out = subprocess.run([sys.executable, script, '--dir', d, '--out', os.path.join(d, 'out'),
                              '--cols', str(COLS), '--rows', str(ROWS), '--square', str(SQ)],
                             capture_output=True, text=True, check=True).stdout
    print(out)
    baseline = float(re.search(r'baseline ([\d.]+) mm', out).group(1)) / 1000
    angle = float(re.search(r'rotation between cameras: ([\d.]+) deg', out).group(1))
    true_angle = np.degrees(np.linalg.norm(TRUE_ROT))
    assert abs(baseline - TRUE_BASELINE) < 0.001, baseline
    assert abs(angle - true_angle) < 0.1, angle
    assert 'FAIL' not in out
    print(f'OK: baseline {baseline*1000:.1f} mm (true {TRUE_BASELINE*1000:.0f}), '
          f'rotation {angle:.2f} deg (true {true_angle:.2f})')


if __name__ == '__main__':
    main()
