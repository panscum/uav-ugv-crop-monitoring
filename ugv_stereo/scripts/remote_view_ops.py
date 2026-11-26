"""Image and point-cloud reduction for remote viewing. No ROS needed.

Raw stereo topics are far too big for Wi-Fi (about 0.9 MB per camera image and
several MB per point cloud). These functions make small versions: a coloured
depth image and camera image as JPEG, and a thinned point cloud.
"""
import cv2
import numpy as np


def colorize_disparity(disp, min_disp, max_disp, f=None, baseline=None, scale=0.5):
    """Colour a disparity image (float, pixels): near = warm, far = cool, no match = black.
    If f (px) and baseline (m) are given, a distance scale is drawn."""
    d = np.asarray(disp, np.float32)
    valid = np.isfinite(d) & (d > max(min_disp, 0.5))
    norm = np.zeros(d.shape, np.uint8)
    span = max(max_disp - min_disp, 1e-6)
    norm[valid] = np.clip((d[valid] - min_disp) / span * 255, 0, 255).astype(np.uint8)
    img = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
    img[~valid] = 0
    if scale != 1.0:
        img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    # colour bar with distances, along the bottom
    h, w = img.shape[:2]
    bar = cv2.applyColorMap(np.linspace(0, 255, w).astype(np.uint8)[None, :].repeat(10, 0), cv2.COLORMAP_TURBO)
    img = np.vstack([img, bar, np.zeros((16, w, 3), np.uint8)])
    if f and baseline:
        for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
            dv = min_disp + frac * span
            label = f'{f * baseline / dv:.1f}m' if dv > 0.5 else 'far'
            x = int(np.clip(frac * w - 12, 0, w - 34))
            cv2.putText(img, label, (x, h + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1)
    valid_pct = 100.0 * valid.mean() if valid.size else 0.0
    cv2.putText(img, f'{valid_pct:.0f}% matched', (5, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return img, valid_pct


def colorize_depth(depth, near=0.3, far=6.0, scale=0.5):
    """Colour a depth image (metres, or millimetres if integer; 0 = no depth) the same way
    as colorize_disparity: near = warm, far = cool, with a distance scale."""
    z = np.asarray(depth)
    z = z.astype(np.float32) / 1000.0 if np.issubdtype(z.dtype, np.integer) else z.astype(np.float32)
    k = 100.0                                   # pseudo-disparity = k / z, so the scale reads in metres
    with np.errstate(divide='ignore', invalid='ignore'):
        d = np.where(np.isfinite(z) & (z > 0), k / z, 0.0)
    return colorize_disparity(d, k / far, k / near, f=1.0, baseline=k, scale=scale)


def encode_jpeg(img, quality=70, scale=1.0):
    if scale != 1.0:
        img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    return buf.tobytes() if ok else None


def thin_cloud(data, point_step, x_offset, max_points, rng=None):
    """Keep at most max_points valid points from raw PointCloud2 bytes.
    Returns (bytes, count). Invalid (NaN) points are dropped."""
    raw = np.frombuffer(bytes(data), np.uint8)
    n = len(raw) // point_step
    rows = raw[: n * point_step].reshape(n, point_step)
    x = rows[:, x_offset:x_offset + 4].copy().view('<f4').ravel()
    idx = np.flatnonzero(np.isfinite(x))
    if len(idx) > max_points:
        rng = rng if rng is not None else np.random.default_rng()
        idx = np.sort(rng.choice(idx, max_points, replace=False))
    return rows[idx].tobytes(), len(idx)
