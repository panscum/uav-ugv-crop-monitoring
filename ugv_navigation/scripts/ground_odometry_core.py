"""How far the UGV has moved, from the RealSense alone (no wheel encoders). No ROS.

"Depth-enabled optical flow":
  1. the ground plane comes from the depth image (the same fit as the furrow follower),
  2. corners on the ground are tracked from one colour frame to the next (optical flow);
     green pixels (plants, which move in the wind) are left out, straw and soil are used,
  3. each tracked corner is put on the ground plane, in metres; corners whose depth says
     they are above or below the ground are dropped,
  4. the turn between the two frames comes from the gyro (more reliable than the camera),
  5. the move is the robust average of how far the corners shifted, once the turn is undone.

Robot frame: x forward, y left; turns + = left. Each frame gives (dx, dy, dyaw): where the
robot is now, seen from where it was at the previous frame.
"""
import math
import os
import sys
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ugv_corridor_following', 'scripts'))
from row_fusion_core import FusionParams, depth_to_points, fit_ground   # noqa: E402


@dataclass
class OdomParams:
    camera_height: float = 0.17       # m, only until the ground has been seen
    camera_x: float = 0.20            # m, camera ahead of the robot centre
    camera_left: float = 0.0          # m, camera left of the centre line
    camera_yaw_deg: float = 0.0       # if the camera points left (+) of straight ahead
    near: float = 0.30                # m ahead: corners used between these distances
    far: float = 2.5
    side: float = 1.2                 # m to each side
    max_corners: int = 160
    min_corners: int = 70             # look for new corners below this many
    min_inliers: int = 12             # fewer agreeing corners: the frame gives no answer
    inlier_tol: float = 0.03          # m, a corner agrees if within this of the average move
    depth_tol: float = 0.06           # m (+3 % of range): corner must lie on the ground
    green_split: float = 0.09         # excess green above this = plant, not used
    max_speed: float = 3.0            # m/s; anything faster is a mismatch
    plane_hold_s: float = 0.5         # keep the last ground plane this long if a fit fails


@dataclass
class OdomStep:
    valid: bool = False
    t0: float = 0.0
    t1: float = 0.0
    dx: float = 0.0
    dy: float = 0.0
    dyaw: float = 0.0
    inliers: int = 0
    tracked: int = 0
    note: str = ''


def rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


class GroundOdometry:
    def __init__(self, prm=None, seed=0):
        self.prm = prm or OdomParams()
        self.rng = np.random.default_rng(seed)
        self.Kd = self.Kc = self.R = self.t = None
        self.up = None                         # gravity 'up' in the camera frame (accelerometer)
        self.gyro = deque(maxlen=2000)         # (t, yaw integrated about up, rad, + = left)
        self.plane = None                      # (n, h) in the depth camera frame, and its time
        self.plane_t = None
        self.prev = None                       # (t, grey image, corner pixels (N,2), ground (N,2) robot frame)
        self.vel = np.zeros(2)                 # last measured velocity (m/s, robot frame), for prediction

    # ------------------------------------------------------------------ inputs
    def on_accel(self, a, dt=0.005):
        n = float(np.linalg.norm(a))
        if not 8.5 < n < 11.0:
            return
        u = np.asarray(a, float) / n
        self.up = u if self.up is None else self.up + min(1.0, dt / 0.5) * (u - self.up)
        self.up = self.up / np.linalg.norm(self.up)

    def on_gyro(self, t, w):
        """Angular velocity (rad/s, camera/IMU frame). Needs on_accel first (to know 'up')."""
        if self.up is None:
            return
        rate = float(np.asarray(w, float) @ self.up)
        y = 0.0
        if self.gyro:
            t0, y0 = self.gyro[-1]
            if t <= t0:
                return
            y = y0 + rate * min(t - t0, 0.05)
        self.gyro.append((t, y))

    def yaw_between(self, t0, t1):
        """Turn (rad, + = left) between two times from the gyro, or None if it doesn't cover them."""
        if len(self.gyro) < 2 or self.gyro[0][0] > t0 + 0.02 or self.gyro[-1][0] < t1 - 0.05:
            return None
        ts = np.array([g[0] for g in self.gyro])
        ys = np.array([g[1] for g in self.gyro])
        return float(np.interp(t1, ts, ys) - np.interp(t0, ts, ys))

    def ready(self):
        return all(x is not None for x in (self.Kd, self.Kc, self.R, self.t, self.up))

    # ------------------------------------------------------------------ geometry
    def _ground(self, depth_m, t):
        pts = depth_to_points(depth_m, self.Kd)
        pts = pts[pts[:, 2] < 3.5]
        if len(pts) > 20000:
            pts = pts[::len(pts) // 20000 + 1]
        fp = FusionParams(camera_height=self.prm.camera_height)
        g = fit_ground(pts, self.up, fp, self.rng, None if self.plane is None else self.plane)
        if g is not None:
            self.plane, self.plane_t = g, t
        elif self.plane_t is None or t - self.plane_t > self.prm.plane_hold_s:
            self.plane = None
        return self.plane

    def _frame_axes(self, plane):
        """Ground plane in the colour camera frame and the robot's forward/left axes on it."""
        n, h = plane
        nc = self.R @ n
        hc = h - float(nc @ self.t)
        z = np.array([0.0, 0.0, 1.0])
        fwd = z - (z @ nc) * nc
        fwd /= np.linalg.norm(fwd)
        left = np.cross(nc, fwd)
        a = math.radians(self.prm.camera_yaw_deg)       # camera turned left by a
        fwd, left = math.cos(a) * fwd - math.sin(a) * left, math.sin(a) * fwd + math.cos(a) * left
        return nc, hc, fwd, left

    def _to_ground(self, px, axes):
        """Pixels (N,2) -> ground points (N,2) in the robot frame, 3-D points (N,3), and a mask."""
        nc, hc, fwd, left = axes
        Ki = np.linalg.inv(self.Kc)
        rays = np.column_stack([px, np.ones(len(px))]) @ Ki.T
        den = rays @ nc
        lam = np.where(np.abs(den) > 1e-6, -hc / np.where(np.abs(den) > 1e-6, den, 1.0), -1.0)
        X = rays * lam[:, None]
        f, l = X @ fwd, X @ left
        p = self.prm
        ok = (lam > 0) & (f > p.near) & (f < p.far) & (np.abs(l) < p.side)
        g = np.column_stack([f + p.camera_x, l + p.camera_left])
        return g, X, ok

    def _to_pixels(self, g, axes):
        """Ground points (N,2) in the robot frame -> colour pixels (N,2) and a mask (in front, in view)."""
        nc, hc, fwd, left = axes
        p = self.prm
        X = (-hc * nc)[None, :] + (g[:, :1] - p.camera_x) * fwd + (g[:, 1:2] - p.camera_left) * left
        z = X[:, 2]
        ok = z > 0.05
        px = np.zeros((len(g), 2))
        px[ok] = (X[ok, :2] / z[ok, None]) * [self.Kc[0, 0], self.Kc[1, 1]] + [self.Kc[0, 2], self.Kc[1, 2]]
        return px, ok

    def _on_ground(self, X, depth_m):
        """True where the depth image agrees the point is on the ground (or has no depth there)."""
        q = (X - self.t) @ self.R                       # colour -> depth camera frame
        H, W = depth_m.shape
        ok = np.ones(len(X), bool)
        z = q[:, 2]
        good = z > 0.05
        u = np.full(len(X), -1)
        v = np.full(len(X), -1)
        u[good] = np.round(q[good, 0] / z[good] * self.Kd[0, 0] + self.Kd[0, 2]).astype(int)
        v[good] = np.round(q[good, 1] / z[good] * self.Kd[1, 1] + self.Kd[1, 2]).astype(int)
        inside = good & (u >= 0) & (u < W) & (v >= 0) & (v < H)
        zm = np.zeros(len(X))
        zm[inside] = depth_m[v[inside], u[inside]]
        has = inside & (zm > 0.1)
        ok[has] = np.abs(zm[has] - z[has]) < self.prm.depth_tol + 0.03 * z[has]
        return ok

    def _detect(self, grey, rgb, axes, keep):
        """New corners on the ground (not green), away from the corners already tracked."""
        h, w = grey.shape
        mask = np.zeros((h, w), np.uint8)
        ys, xs = np.mgrid[8:h:16, 8:w:16]
        cells = np.column_stack([xs.ravel(), ys.ravel()]).astype(float)
        _, _, ok = self._to_ground(cells, axes)
        for (x, y) in cells[ok].astype(int):
            mask[max(0, y - 8):y + 8, max(0, x - 8):x + 8] = 255
        if rgb is not None and self.prm.green_split > 0:
            s = rgb.astype(np.float32)
            exg = (2 * s[..., 1] - s[..., 0] - s[..., 2]) / (s.sum(2) + 1.0)
            mask[exg > self.prm.green_split] = 0
        for (x, y) in keep.astype(int):
            cv2.circle(mask, (int(x), int(y)), 10, 0, -1)
        n = self.prm.max_corners - len(keep)
        if n <= 0:
            return np.zeros((0, 2))
        c = cv2.goodFeaturesToTrack(grey, n, 0.01, 10, mask=mask, blockSize=7)
        return np.zeros((0, 2)) if c is None else c.reshape(-1, 2).astype(float)

    # ------------------------------------------------------------------ main step
    def process(self, depth, rgb, t):
        """depth (H,W) mm uint16 or m; rgb (H,W,3) or grey (H,W); t seconds. Returns an OdomStep."""
        p = self.prm
        out = OdomStep(t1=t)
        d = depth.astype(np.float32) / 1000 if depth.dtype == np.uint16 else depth.astype(np.float32)
        grey = rgb if rgb.ndim == 2 else cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        colour = None if rgb.ndim == 2 else rgb
        plane = self._ground(d, t)
        if plane is None:
            self.prev = None
            out.note = 'no ground plane'
            return out
        axes = self._frame_axes(plane)
        prev, self.prev = self.prev, None
        keep = np.zeros((0, 2))
        if prev is None or t - prev[0] >= 0.5:
            self.vel = np.zeros(2)
        if prev is not None and t - prev[0] < 0.5 and len(prev[2]):
            t0, g0, px0, gp0 = prev
            out.t0 = t0
            dyaw = self.yaw_between(t0, t)
            out.dyaw = 0.0 if dyaw is None else float(dyaw)      # also when the frame gives no movement
            # where each corner should be now, from the gyro and the last speed: the flow search
            # starts there, so fast turns (50+ pixels per frame) are still followed
            guess = px0.copy()
            if dyaw is not None:
                tau = self.vel * (t - t0)
                pred, okp = self._to_pixels((gp0 - tau) @ rot(dyaw), axes)
                guess[okp] = pred[okp]
            px1, st, _ = cv2.calcOpticalFlowPyrLK(g0, grey, px0.astype(np.float32).reshape(-1, 1, 2),
                                                   guess.astype(np.float32).reshape(-1, 1, 2),
                                                   winSize=(21, 21), maxLevel=3, flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
            back, st2, _ = cv2.calcOpticalFlowPyrLK(grey, g0, px1, px0.astype(np.float32).reshape(-1, 1, 2),
                                                    winSize=(21, 21), maxLevel=3, flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
            px1, back = px1.reshape(-1, 2).astype(float), back.reshape(-1, 2).astype(float)
            good = (st.ravel() == 1) & (st2.ravel() == 1) & (np.linalg.norm(back - px0, axis=1) < 1.0)
            g1, X1, ok1 = self._to_ground(px1, axes)
            good &= ok1 & self._on_ground(X1, d) & np.isfinite(gp0).all(1)
            out.tracked = int(good.sum())
            P, Q = gp0[good], g1[good]
            if dyaw is None:
                out.note = 'no gyro'
            elif len(P) < p.min_inliers:
                out.note = f'only {len(P)} ground corners tracked'
            else:
                tau = P - Q @ rot(dyaw).T             # where the robot is now, in the old frame
                med = np.median(tau, axis=0)
                inl = np.linalg.norm(tau - med, axis=1) < p.inlier_tol
                out.inliers = int(inl.sum())
                if out.inliers < p.min_inliers:
                    out.note = f'corners disagree ({out.inliers} of {len(P)} agree)'
                else:
                    mv = tau[inl].mean(0)
                    dt = max(t - t0, 1e-3)
                    if np.linalg.norm(mv) / dt > p.max_speed:
                        out.note = f'implausible speed {np.linalg.norm(mv) / dt:.1f} m/s'
                    else:
                        out.valid, out.dx, out.dy = True, float(mv[0]), float(mv[1])
                        self.vel = mv / dt
            keep = px1[good]
        # corners for the next frame: the ones still tracked, topped up with new ones
        gk = self._to_ground(keep, axes)[0] if len(keep) else np.zeros((0, 2))
        if len(keep) < p.min_corners:
            new = self._detect(grey, colour, axes, keep)
            if len(new):
                gn, Xn, okn = self._to_ground(new, axes)
                okn &= self._on_ground(Xn, d)
                keep = np.vstack([keep, new[okn]])
                gk = np.vstack([gk, gn[okn]])
        self.prev = (t, grey, keep, gk)
        if not out.note and not out.valid:
            out.note = 'first frame'
        return out


class Track:
    """Adds up OdomSteps into a path (x, y, yaw from the start), for logging and replays."""

    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.distance = 0.0

    def add(self, s):
        if not s.valid:
            self.yaw += s.dyaw                 # it still turned (the distance is unknown)
            return
        c, si = math.cos(self.yaw), math.sin(self.yaw)
        self.x += c * s.dx - si * s.dy
        self.y += si * s.dx + c * s.dy
        self.yaw += s.dyaw
        self.distance += math.hypot(s.dx, s.dy)
