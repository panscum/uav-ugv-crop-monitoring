"""Rectification, disparity and point cloud maths for stereo_depth.py (no ROS).

Kept separate so it can be tested without ROS or cameras.
"""
import cv2
import numpy as np

SGBM_MODES = {
    '3way': cv2.STEREO_SGBM_MODE_SGBM_3WAY,   # multithreaded; fastest on multi-core CPUs
    'sgbm': cv2.STEREO_SGBM_MODE_SGBM,        # 5 directions, one thread (stereo_image_proc full_dp:=false)
    'hh': cv2.STEREO_SGBM_MODE_HH,            # 8 directions, one thread (stereo_image_proc full_dp:=true)
    'hh4': cv2.STEREO_SGBM_MODE_HH4,
}

# point cloud layout: x, y, z, rgb as float32 (rgb packed into the float's bits, as in PCL)
CLOUD_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<f4')])


def calib_from_info(k, d, r, p, width, height):
    """camera_info fields -> dict of numpy arrays."""
    return dict(size=(int(width), int(height)), K=np.array(k, float).reshape(3, 3),
                D=np.array(d, float).ravel(), R=np.array(r, float).reshape(3, 3),
                P=np.array(p, float).reshape(3, 4))


class Rectifier:
    """Undistort and rectify both images with the calibration's maps (built once)."""

    def __init__(self, left, right):
        self.size = left['size']
        self.maps = [cv2.initUndistortRectifyMap(c['K'], c['D'], c['R'], c['P'][:, :3],
                                                 c['size'], cv2.CV_16SC2)
                     for c in (left, right)]
        pl, pr = left['P'], right['P']
        self.f = pl[0, 0]
        self.cx, self.cy = pl[0, 2], pl[1, 2]
        self.baseline = -pr[0, 3] / pr[0, 0]        # metres (P_right[0,3] = -f * B)
        self.doffs = pl[0, 2] - pr[0, 2]            # principal point shift; 0 with zero-disparity rectification
        if self.baseline <= 0:
            raise ValueError('right projection matrix has no baseline: is this a stereo calibration?')

    def rectify(self, img, side):
        m1, m2 = self.maps[0 if side == 'left' else 1]
        return cv2.remap(img, m1, m2, cv2.INTER_LINEAR)


class Matcher:
    """OpenCV SGBM with stereo_image_proc-style parameter names."""

    def __init__(self, mode='3way', correlation_window_size=11, P1=None, P2=None, min_disparity=0,
                 disparity_range=128, uniqueness_ratio=5.0, speckle_size=50, speckle_range=4,
                 disp12_max_diff=2, drop_saturated=True):
        if mode not in SGBM_MODES:
            raise ValueError(f'sgbm_mode must be one of {", ".join(SGBM_MODES)}')
        if disparity_range % 16:
            raise ValueError('disparity_range must be a multiple of 16')
        w = int(correlation_window_size)
        self.min_disparity, self.disparity_range = int(min_disparity), int(disparity_range)
        self.drop_saturated = drop_saturated
        self.sgbm = cv2.StereoSGBM_create(
            minDisparity=self.min_disparity, numDisparities=self.disparity_range, blockSize=w,
            P1=int(P1 if P1 else 8 * w * w), P2=int(P2 if P2 else 32 * w * w),
            disp12MaxDiff=int(disp12_max_diff), uniquenessRatio=int(uniqueness_ratio),
            speckleWindowSize=int(speckle_size), speckleRange=int(speckle_range),
            mode=SGBM_MODES[mode])

    def compute(self, left_gray, right_gray):
        """Disparity in pixels (float32); invalid pixels are -1."""
        d = self.sgbm.compute(left_gray, right_gray).astype(np.float32) / 16.0
        invalid = d < self.min_disparity
        if self.drop_saturated:
            # Objects closer than the search range end up pinned at its top: wrong, not near.
            invalid |= d >= self.min_disparity + self.disparity_range - 1.5
        d[invalid] = -1.0
        return d

    @property
    def max_disparity(self):
        return float(self.min_disparity + self.disparity_range - 1)


def disparity_to_xyz(disp, rect, max_depth=0.0):
    """Organized (H, W, 3) points in the left optical frame (x right, y down, z forward).

    Pixels without a depth, or further than max_depth (if > 0), are NaN.
    """
    h, w = disp.shape
    d = disp - rect.doffs
    valid = (disp > 0) & (d > 0)
    z = np.full((h, w), np.nan, np.float32)
    z[valid] = rect.f * rect.baseline / d[valid]
    if max_depth > 0:
        z[z > max_depth] = np.nan
    u = np.arange(w, dtype=np.float32)[None, :]
    v = np.arange(h, dtype=np.float32)[:, None]
    x = (u - rect.cx) * z / rect.f
    y = (v - rect.cy) * z / rect.f
    return np.dstack([x, y, z])


def pack_cloud(xyz, bgr):
    """(H, W, 3) points + (H, W, 3) BGR colours -> structured array in CLOUD_DTYPE."""
    h, w = xyz.shape[:2]
    out = np.empty((h, w), CLOUD_DTYPE)
    out['x'], out['y'], out['z'] = xyz[..., 0], xyz[..., 1], xyz[..., 2]
    b, g, r = (bgr[..., i].astype(np.uint32) for i in range(3))
    out['rgb'] = ((r << 16) | (g << 8) | b).view(np.float32)
    return out
