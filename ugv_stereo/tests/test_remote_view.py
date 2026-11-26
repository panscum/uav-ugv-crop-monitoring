#!/usr/bin/env python3
"""Check the remote-viewing reductions: coloured disparity, JPEG size, cloud thinning.
No ROS needed.
  python3 tests/test_remote_view.py
"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from remote_view_ops import colorize_depth, colorize_disparity, encode_jpeg, thin_cloud  # noqa: E402


def main():
    # disparity: a ramp with a block of invalid pixels
    disp = np.tile(np.linspace(1, 127, 640, dtype=np.float32), (480, 1))
    disp[100:200, 100:300] = -1
    disp[300:320, :] = np.nan
    img, pct = colorize_disparity(disp, 0.0, 128.0, f=670.0, baseline=0.0993, scale=0.5)
    assert img.shape[1] == 320 and img.dtype == np.uint8
    assert 80 < pct < 95, pct
    assert (img[60, 60] == 0).all(), 'invalid pixels must be black'
    jpg = encode_jpeg(img, 70)
    raw_kb, jpg_kb = 640 * 480 * 3 / 1024, len(jpg) / 1024
    print(f'disparity view: {pct:.0f}% matched, {jpg_kb:.0f} kB as JPEG (raw camera image {raw_kb:.0f} kB)')
    assert jpg_kb < 60

    # RealSense depth image: millimetres, 0 = no depth; near must come out warm (red), far cool (blue)
    depth = np.zeros((240, 424), np.uint16)
    depth[:, :212] = 500                         # 0.5 m
    depth[:, 212:] = 4000                        # 4 m
    depth[:20] = 0
    img, pct = colorize_depth(depth, scale=1.0)
    assert 88 < pct < 94, pct
    assert (img[10, 350] == 0).all(), 'no depth must be black'
    near, far = img[120, 100].astype(int), img[120, 300].astype(int)
    assert near[2] > near[0] and far[0] > far[2], (near, far)   # BGR: red near, blue far
    print(f'depth view (RealSense): {pct:.0f}% with depth, near drawn warm and far cool')

    cam = (np.random.default_rng(0).uniform(0, 255, (480, 640, 3))).astype(np.uint8)
    cam = cv2.GaussianBlur(cam, (0, 0), 3)
    small = encode_jpeg(cam, 70, 0.5)
    print(f'camera view: {len(small) / 1024:.0f} kB as half-size JPEG')

    # point cloud: 32-byte points like stereo_image_proc, a third NaN
    n, step = 307200, 32
    pts = np.zeros(n, dtype=np.dtype({'names': ['x', 'y', 'z', 'rgb'], 'formats': ['<f4'] * 4,
                                      'offsets': [0, 4, 8, 16], 'itemsize': step}))
    rng = np.random.default_rng(1)
    pts['x'], pts['y'], pts['z'] = rng.normal(size=(3, n))
    pts['x'][: n // 3] = np.nan
    data, count = thin_cloud(pts.tobytes(), step, 0, 15000, rng)
    assert count == 15000 and len(data) == count * step
    kept = np.frombuffer(data, dtype=pts.dtype)
    assert np.isfinite(kept['x']).all(), 'NaN points must be dropped'
    print(f'point cloud: {n * step / 1e6:.1f} MB -> {len(data) / 1e6:.2f} MB ({count} points)')
    # the cloud exactly as stereo_depth.py packs it: organized 640x480, 16-byte x,y,z,rgb, NaN = no depth
    from stereo_depth_ops import CLOUD_DTYPE, pack_cloud
    xyz = rng.normal(size=(480, 640, 3)).astype(np.float32)
    xyz[:, :128] = np.nan                                   # blind strip on the left
    xyz[200:300] = np.nan
    bgr = rng.integers(0, 255, (480, 640, 3), dtype=np.uint8)
    cloud = pack_cloud(xyz, bgr)
    data, count = thin_cloud(cloud.tobytes(), CLOUD_DTYPE.itemsize, CLOUD_DTYPE.fields['x'][1], 15000, rng)
    kept = np.frombuffer(data, dtype=CLOUD_DTYPE)
    assert count == 15000 and np.isfinite(kept['x']).all()
    print(f'stereo_depth.py cloud: {cloud.nbytes / 1e6:.1f} MB -> {len(data) / 1e6:.2f} MB ({count} points)')
    print('OK: remote view reductions behave as expected')


if __name__ == '__main__':
    main()
