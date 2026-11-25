#!/usr/bin/env python3
"""Check align_check.py on ray-traced images with a known camera misalignment.

The right camera is placed 100 mm to the right of the left one and turned by a
known pitch, yaw and roll. Both the checkerboard and the scene (feature) modes
must recover those angles with the right signs, and report "aligned" for
parallel cameras. No ROS or cameras needed.
  python3 tests/test_align_check.py
"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from align_check import advice, angles, measure  # noqa: E402

SIZE = (640, 480)
LENS_L = (np.array([[600, 0, 325], [0, 597, 242], [0, 0, 1.]]), np.array([0.08, -0.19, 0, 0, 0]), SIZE)
LENS_R = (np.array([[615, 0, 300], [0, 612, 265], [0, 0, 1.]]), np.array([0.02, -0.18, 0, 0, 0]), SIZE)
COLS, ROWS, SQ = 6, 9, 0.0211


def right_camera(pitch, yaw, roll):
    """Right camera axes in the left frame (pitch + = down, yaw + = right, roll + = clockwise)."""
    return cv2.Rodrigues(np.radians([-pitch, yaw, roll]))[0]


def planes(with_board):
    rng = np.random.default_rng(7)
    noise = cv2.GaussianBlur(rng.integers(0, 256, (1400, 1800), dtype=np.uint8), (5, 5), 0)
    noise = cv2.normalize(noise, None, 0, 255, cv2.NORM_MINMAX)
    out = [  # (origin, u axis, v axis, texture, metres per texel, texel of origin)
        (np.array([0, 0, 2.5]), np.array([1., 0, 0]), np.array([0, 1., 0]), noise, 0.003, (900, 700)),
        (np.array([0.15, 0.05, 1.1]), np.array([np.cos(0.5), 0, np.sin(0.5)]), np.array([0, 1., 0]),
         noise[::-1].copy(), 0.0015, (150, 150)),            # a slanted panel: not a single plane
    ]
    if with_board:
        px, m = 40, 40
        tex = np.full(((ROWS + 1) * px + 2 * m, (COLS + 1) * px + 2 * m), 255, np.uint8)
        for j in range(ROWS + 1):
            for i in range(COLS + 1):
                if (i + j) % 2 == 0:
                    tex[m + j * px:m + (j + 1) * px, m + i * px:m + (i + 1) * px] = 0
        Rb = cv2.Rodrigues(np.array([0.35, -0.3, 0.1]))[0]
        origin = np.array([-0.06, -0.09, 0.8])
        # texel centres sit on whole coordinates, so the square corners are at m + px - 0.5
        out.insert(0, (origin, Rb[:, 0], Rb[:, 1], tex, SQ / px, (m + px - 0.5, m + px - 0.5)))
    return out


def render(lens, Rc, centre, scene):
    """Ray-trace each raw (distorted) pixel of a camera onto the nearest plane."""
    K, D, size = lens
    u, v = np.meshgrid(np.arange(size[0], dtype=np.float64), np.arange(size[1], dtype=np.float64))
    # iterate to convergence: the default few iterations would bend the rendered image slightly
    n = cv2.undistortPointsIter(np.dstack([u, v]).reshape(-1, 1, 2), K, D, None, None,
                                (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-10)).reshape(-1, 2)
    rays = np.column_stack([n, np.ones(len(n))]) @ Rc.T            # into the left frame
    best = np.full(len(rays), np.inf)
    img = np.full(len(rays), 128.0)
    for origin, ua, va, tex, scale, (ox, oy) in scene:
        normal = np.cross(ua, va)
        s = ((origin - centre) @ normal) / (rays @ normal)
        hit = centre + rays * s[:, None]
        tu = (hit - origin) @ ua / scale + ox
        tv = (hit - origin) @ va / scale + oy
        inside = (s > 0) & (s < best) & (tu >= 0) & (tv >= 0) & (tu < tex.shape[1] - 1) & (tv < tex.shape[0] - 1)
        vals = cv2.remap(tex, tu.astype(np.float32).reshape(size[1], size[0]),
                         tv.astype(np.float32).reshape(size[1], size[0]), cv2.INTER_LINEAR).ravel()
        img[inside] = vals[inside]
        best[inside] = s[inside]
    return cv2.GaussianBlur(img.reshape(size[1], size[0]).astype(np.uint8), (3, 3), 0)


def pair(pitch, yaw, roll, with_board):
    scene = planes(with_board)
    Rc = right_camera(pitch, yaw, roll)
    return render(LENS_L, np.eye(3), np.zeros(3), scene), render(LENS_R, Rc, np.array([0.10, 0, 0]), scene)


def main():
    # angles() must undo right_camera() exactly
    a = angles(right_camera(2.0, -1.0, 0.5).T)
    assert np.allclose([a['pitch'], a['yaw'], a['roll']], [2.0, -1.0, 0.5], atol=1e-6), a

    true = dict(pitch=2.0, yaw=-1.0, roll=0.5)
    for with_board, mode, tol in ((True, 'board', 0.3), (False, 'scene', 0.4)):
        left, right = pair(true['pitch'], true['yaw'], true['roll'], with_board)
        p = measure(left, right, LENS_L, LENS_R, (COLS, ROWS), SQ)
        assert p is not None and p['mode'] == mode, p
        got = angles(p['R'])
        print(f'{mode:5s}: pitch {got["pitch"]:+.2f} yaw {got["yaw"]:+.2f} roll {got["roll"]:+.2f} '
              f'(true +2.00 -1.00 +0.50) -> {advice(got)}')
        for k in true:
            assert abs(got[k] - true[k]) < tol, (mode, k, got[k])
        if mode == 'board':
            t = p['T'] * 1000
            assert abs(np.linalg.norm(t) - 100) < 3 and abs(t[2]) < 3, t

    # independent check of the sign: a camera pitched down sees things higher in its image.
    # Compare with a level camera, because the two lenses' principal points differ.
    def row_shift(pitch):
        left, right = pair(pitch, 0, 0, False)
        sift = cv2.SIFT_create(2000)
        kl, dl = sift.detectAndCompute(left, None)
        kr, dr = sift.detectAndCompute(right, None)
        good = [m for m, n in cv2.BFMatcher().knnMatch(dl, dr, k=2) if m.distance < 0.7 * n.distance]
        return np.median([kl[m.queryIdx].pt[1] - kr[m.trainIdx].pt[1] for m in good])
    dv = row_shift(2.0) - row_shift(0.0)
    expected = LENS_R[0][1, 1] * np.tan(np.radians(2.0))
    assert abs(dv - expected) < 3, (dv, expected)
    print(f'pitched-down right camera sees the scene {dv:.1f} px higher (expected {expected:.1f})')

    # parallel cameras read as aligned
    left, right = pair(0, 0, 0, True)
    p = measure(left, right, LENS_L, LENS_R, (COLS, ROWS), SQ)
    assert advice(angles(p['R'])) == 'aligned', angles(p['R'])
    print('OK: both modes recover the camera angles with the right signs')


if __name__ == '__main__':
    main()
