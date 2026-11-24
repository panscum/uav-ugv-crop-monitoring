#!/usr/bin/env python3
"""Check rect_check.py on rendered images with a known camera geometry.

Renders a textured wall 1.5 m ahead into two virtual cameras, calibrated
exactly. The rectified rows must line up (PASS). Then the right camera is
tilted by 2 deg without updating the calibration, as if it had been bumped:
the check must report the offset and fail. No ROS or cameras needed.
  python3 tests/test_rect_check.py
"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from rect_check import check_pair, verdict  # noqa: E402

SIZE = (640, 480)
KL = np.array([[620, 0, 320], [0, 620, 240], [0, 0, 1.]])
KR = np.array([[630, 0, 315], [0, 630, 245], [0, 0, 1.]])
D = np.zeros(5)
R_LR = cv2.Rodrigues(np.array([0.01, -0.02, 0.005]))[0]
T_LR = np.array([[-0.10], [0.0], [0.0]])   # column vector: OpenCV 5 rejects a flat (3,) array


def calibration():
    R1, R2, P1, P2, *_ = cv2.stereoRectify(KL, D, KR, D, SIZE, R_LR, T_LR,
                                           flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    cam = lambda K, R, P: dict(size=SIZE, K=K, D=D.reshape(1, 5), R=R, P=P)
    return cam(KL, R1, P1), cam(KR, R2, P2)


def render(extra_pitch_deg=0.0, depth=1.5):
    rng = np.random.default_rng(3)
    tex = cv2.GaussianBlur(rng.integers(0, 256, (900, 1200), dtype=np.uint8), (5, 5), 0)
    tex = cv2.normalize(tex, None, 0, 255, cv2.NORM_MINMAX)
    a = 0.002   # metres per texture pixel: a 2.4 x 1.8 m wall
    A = np.array([[a, 0, -a * 600], [0, a, -a * 450], [0, 0, depth]])
    tilt = cv2.Rodrigues(np.array([np.radians(extra_pitch_deg), 0, 0]))[0]
    out = []
    for K, R, t in ((KL, np.eye(3), np.zeros(3)), (KR, tilt @ R_LR, tilt @ T_LR)):
        H = K @ (R @ A + np.outer(t, [0, 0, 1]))
        out.append(cv2.warpPerspective(tex, H, SIZE, borderValue=128))
    return out


def main():
    cl, cr = calibration()

    ok = check_pair(*render(), cl, cr)
    print(f'calibrated: row offset {ok["dy"]:+.2f} px, {ok["matches"]} matches')
    assert verdict(ok['dy']) == 'PASS', ok

    moved = check_pair(*render(extra_pitch_deg=2.0), cl, cr)
    expected = 620 * np.tan(np.radians(2.0))
    print(f'right camera tilted 2 deg: row offset {moved["dy"]:+.2f} px '
          f'(expected about {expected:.0f}), pitch {moved["pitch_deg"]:+.2f} deg')
    assert verdict(moved['dy']) == 'FAIL', moved
    assert abs(abs(moved['dy']) - expected) < 4, moved
    assert abs(abs(moved['pitch_deg']) - 2.0) < 0.4, moved

    blank = np.full(SIZE[::-1], 128, np.uint8)
    none = check_pair(blank, blank, cl, cr)
    assert none['dy'] is None and verdict(none['dy']) == 'FAIL', none
    print('OK: rect_check passes a calibrated pair, fails a moved camera and a blank scene')


if __name__ == '__main__':
    main()
