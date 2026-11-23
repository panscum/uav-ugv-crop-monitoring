#!/usr/bin/env python3
"""Check that normalization makes two differently-exposed images consistent.

Simulates the C920 pair: the right camera is darker, lower-contrast and has a
different gamma. After normalization the right image's brightness should be
much closer to the left's, and the preview should have the expected layout.
Needs only numpy and OpenCV (no ROS, no cameras).
  python3 tests/test_normalize.py
"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from stereo_image_ops import Normalizer, make_preview  # noqa: E402


def scene(seed=0, h=480, w=640):
    rng = np.random.default_rng(seed)
    base = cv2.GaussianBlur(rng.uniform(0, 255, (h // 8, w // 8)).astype(np.float32), (0, 0), 2)
    base = cv2.resize(base, (w, h), interpolation=cv2.INTER_CUBIC)
    base += rng.normal(0, 12, (h, w))                      # fine texture
    base = np.clip(base, 0, 255).astype(np.uint8)
    return cv2.cvtColor(base, cv2.COLOR_GRAY2BGR)


def lightness(bgr):
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[:, :, 0].astype(np.float32)


def main():
    left = scene()
    # right camera: same view shifted 20 px (disparity), darker, flatter, different gamma
    right = np.roll(left, -20, axis=1).astype(np.float32) / 255.0
    right = (np.power(right, 1.4) * 0.7 + 0.05) * 255
    right = np.clip(right, 0, 255).astype(np.uint8)

    overlap = (slice(None), slice(40, 600))               # ignore the rolled-over edge
    aligned_left = np.roll(left, -20, axis=1)
    before = np.abs(lightness(aligned_left) - lightness(right))[overlap].mean()

    norm = Normalizer(clahe_clip=0, hist_match=True, hist_smooth=1.0)   # matching only
    _, r_matched = norm(left, right)
    after = np.abs(lightness(aligned_left) - lightness(r_matched))[overlap].mean()
    print(f'mean lightness difference: before {before:.1f}, after histogram matching {after:.1f}')
    assert after < before * 0.4, (before, after)

    norm = Normalizer(clahe_clip=2.0, clahe_tiles=8, hist_match=True)
    l_out, r_out = norm(left, right)
    assert l_out.shape == left.shape and l_out.dtype == np.uint8
    assert r_out.shape == right.shape and r_out.dtype == np.uint8

    # badly underexposed right camera (like a camera whose settings were reset):
    # the stretch must be limited instead of amplifying noise 8x
    dark = np.clip(np.roll(left, -20, axis=1).astype(np.float32) * 0.12, 0, 255).astype(np.uint8)
    norm = Normalizer(clahe_clip=0, hist_match=True, hist_smooth=1.0, max_stretch=2.0)
    _, d_out = norm(left, dark)
    grow = lightness(d_out)[overlap].std() / lightness(dark)[overlap].std()
    print(f'dark right camera: wanted {norm.stretch:.1f}x stretch, limited={norm.limited}, '
          f'contrast grew {grow:.2f}x')
    assert norm.limited and norm.stretch > 4
    assert grow < 2.3, grow

    pv = make_preview((left, right), (l_out, r_out), lines=True, scale=0.5)
    assert pv.shape == (480, 640, 3), pv.shape            # 2x2 grid of 640x480 at half size
    pv = make_preview((left, right), None, lines=False, scale=1.0)
    assert pv.shape == (480, 1280, 3), pv.shape            # one row, full size
    print('OK: normalization and preview behave as expected')


if __name__ == '__main__':
    main()
