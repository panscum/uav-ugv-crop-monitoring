"""Corridor geometry from a stereo point cloud: floor, walls, offset, heading.

Kept free of ROS so it can be tested on simulated corridors.

Coordinates
-----------
Input points are in the camera's optical frame: x right, y down, z forward.
They are converted to a ground-aligned frame:
    forward  along the floor, in the direction the camera looks
    left     along the floor, to the robot's left
    height   above the floor
The floor is found in every frame (RANSAC plane fit), so the robot pitching
and rolling on its suspension doesn't tilt the result. If the floor can't be
found (e.g. a shiny floor full of reflections), the configured camera height
and pitch are used instead.

Sign conventions (ROS: positive angular velocity turns left)
    offset   > 0 : the corridor centre is to the robot's LEFT  -> steer left
    heading  > 0 : the corridor runs to the robot's LEFT       -> steer left
"""
from dataclasses import dataclass, field
from typing import Optional

import numpy as np


@dataclass
class Params:
    camera_height: float = 0.30      # m, camera above the floor (fallback only)
    camera_pitch_deg: float = 0.0    # degrees the camera is tilted down (fallback + floor search)
    max_points: int = 20000          # random subsample of the cloud for speed
    # floor
    floor_min_forward: float = 0.4
    floor_max_forward: float = 3.0
    floor_tolerance: float = 0.03    # m, plane inlier distance
    floor_max_tilt_deg: float = 25.0 # accept floor planes within this angle of the expected one
    floor_min_inliers: int = 300
    # walls
    wall_min_height: float = 0.20    # m above the floor (drops floor points and reflections)
    wall_max_height: float = 1.50
    wall_min_forward: float = 0.5
    wall_max_forward: float = 3.0
    wall_min_lateral: float = 0.15   # ignore points almost straight ahead
    wall_max_lateral: float = 2.5
    wall_tolerance: float = 0.05     # m, line inlier distance
    wall_min_inliers: int = 60
    wall_min_extent: float = 0.8     # m of wall seen along the corridor, for a reliable angle
    wall_max_angle_deg: float = 40.0
    ransac_iterations: int = 150
    wall_min_distance: float = 0.05  # m; a line closer than this to the robot has no clear side
    max_wall_mismatch_deg: float = 20.0  # the two sides must run in about the same direction


@dataclass
class Wall:
    slope: float        # d(left)/d(forward)
    intercept: float    # left coordinate of the wall at forward = 0 (m)
    inliers: int
    extent: float       # m of wall seen along the corridor

    @property
    def angle(self):
        return float(np.arctan(self.slope))

    @property
    def distance(self):
        """Perpendicular distance from the robot to the wall (m, always >= 0)."""
        return abs(self.intercept) / float(np.hypot(1.0, self.slope))


@dataclass
class Estimate:
    valid: bool = False
    offset: float = 0.0              # m, + = corridor centre is to the left
    heading: float = 0.0             # rad, + = corridor runs to the left
    left: Optional[Wall] = None
    right: Optional[Wall] = None
    width: Optional[float] = None    # m, when both walls are seen
    floor_fitted: bool = False
    note: str = ''
    # for the debug view: points in the ground frame (forward, left, height) and their class
    ground_points: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    point_class: np.ndarray = field(default_factory=lambda: np.zeros(0, np.uint8))  # 0 other, 1 floor, 2 left wall, 3 right wall


def expected_up(pitch_deg):
    """World 'up' in the optical frame for a camera tilted down by pitch."""
    p = np.radians(pitch_deg)
    return np.array([0.0, -np.cos(p), -np.sin(p)])


def fit_floor(pts, prm, rng):
    """RANSAC plane through floor points. Returns (up, d, inlier_mask) with
    height = pts @ up + d, or None."""
    up0 = expected_up(prm.camera_pitch_deg)
    # floor candidates: in front of the camera and below it
    cand = pts[(pts[:, 2] > prm.floor_min_forward) & (pts[:, 2] < prm.floor_max_forward)
               & (pts @ up0 < -0.05)]
    if len(cand) < prm.floor_min_inliers:
        return None
    if len(cand) > 5000:
        cand = cand[rng.choice(len(cand), 5000, replace=False)]
    cos_max = np.cos(np.radians(prm.floor_max_tilt_deg))
    best, best_count = None, 0
    for _ in range(prm.ransac_iterations):
        a, b, c = cand[rng.choice(len(cand), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        if n @ up0 < 0:
            n = -n
        if n @ up0 < cos_max:                     # too steep to be the floor (e.g. a wall)
            continue
        d = -n @ a
        count = int((np.abs(cand @ n + d) < prm.floor_tolerance).sum())
        if count > best_count:
            best, best_count = (n, d), count
    if best is None or best_count < prm.floor_min_inliers:
        return None
    # refine with a least-squares plane through the inliers
    n, d = best
    inl = cand[np.abs(cand @ n + d) < prm.floor_tolerance]
    centroid = inl.mean(axis=0)
    _, _, vt = np.linalg.svd(inl - centroid, full_matrices=False)
    n = vt[2] if vt[2] @ up0 > 0 else -vt[2]
    d = -n @ centroid
    if d <= 0:                                    # camera must be above the floor
        return None
    return n, d


def ground_frame(up):
    """Unit vectors (forward, left) on the floor plane, from the camera's view direction."""
    z = np.array([0.0, 0.0, 1.0])
    fwd = z - (z @ up) * up
    fwd /= np.linalg.norm(fwd)
    left = np.cross(up, fwd)
    return fwd, left


def fit_wall(f, l, prm, rng):
    """RANSAC line left = slope * forward + intercept.

    Returns (Wall or None, inlier mask), or None if there is no line at all. Wall is None
    when the best line isn't usable (too short); its points can then be set aside."""
    n = len(f)
    if n < prm.wall_min_inliers:
        return None
    max_slope = np.tan(np.radians(prm.wall_max_angle_deg))
    best, best_mask = None, None
    best_count = 0
    for _ in range(prm.ransac_iterations):
        i, j = rng.choice(n, 2, replace=False)
        if abs(f[j] - f[i]) < 0.1:
            continue
        slope = (l[j] - l[i]) / (f[j] - f[i])
        if abs(slope) > max_slope:
            continue
        intercept = l[i] - slope * f[i]
        mask = np.abs(l - (slope * f + intercept)) / np.hypot(1, slope) < prm.wall_tolerance
        count = int(mask.sum())
        if count > best_count:
            best, best_mask, best_count = (slope, intercept), mask, count
    if best is None or best_count < prm.wall_min_inliers:
        return None
    slope, intercept = np.polyfit(f[best_mask], l[best_mask], 1)
    extent = float(f[best_mask].max() - f[best_mask].min())
    if extent < prm.wall_min_extent or abs(slope) > max_slope:
        return None, best_mask
    return Wall(float(slope), float(intercept), best_count, extent), best_mask


def find_walls(f, l, prm, rng, max_lines=4):
    """The left and right walls among the points. Returns [(side, Wall, point indices)].

    Lines are found among ALL the points and given a side by where they pass the ROBOT
    (the sign of the intercept), not by which side their points are on: when the robot is
    turned, the left wall ahead crosses to the right of its centre line, and splitting the
    points by side first used to turn it into a "right" wall and flip the steering."""
    left = np.arange(len(f))
    found = {}
    for _ in range(max_lines):
        res = fit_wall(f[left], l[left], prm, rng) if len(left) else None
        if res is None:
            break
        wall, mask = res
        if wall is not None and wall.distance >= prm.wall_min_distance:
            side = 'left' if wall.intercept > 0 else 'right'
            found.setdefault(side, (wall, left[mask]))      # the best-supported line of that side
        left = left[~mask]
        if len(found) == 2:
            break
    return [(side, *found[side]) for side in found]


def estimate(points, prm=Params(), last_width=None, rng=None):
    """Estimate corridor offset and heading from an (N, 3) array of optical-frame points.

    last_width: corridor width from earlier frames, used when only one wall is seen."""
    rng = rng if rng is not None else np.random.default_rng()
    pts = points[np.isfinite(points).all(axis=1)]
    if len(pts) > prm.max_points:
        pts = pts[rng.choice(len(pts), prm.max_points, replace=False)]
    est = Estimate()
    if len(pts) < 100:
        est.note = 'too few points'
        return est

    floor = fit_floor(pts, prm, rng)
    if floor is not None:
        up, d = floor
        est.floor_fitted = True
    else:
        up, d = expected_up(prm.camera_pitch_deg), prm.camera_height
    fwd_axis, left_axis = ground_frame(up)
    f, l, h = pts @ fwd_axis, pts @ left_axis, pts @ up + d
    est.ground_points = np.column_stack([f, l, h])
    cls = np.zeros(len(pts), np.uint8)
    cls[np.abs(h) < prm.floor_tolerance * 2] = 1

    in_band = ((h > prm.wall_min_height) & (h < prm.wall_max_height)
               & (f > prm.wall_min_forward) & (f < prm.wall_max_forward)
               & (np.abs(l) > prm.wall_min_lateral) & (np.abs(l) < prm.wall_max_lateral))
    idx = np.flatnonzero(in_band)
    for side, wall, members in find_walls(f[idx], l[idx], prm, rng):
        setattr(est, side, wall)
        cls[idx[members]] = 2 if side == 'left' else 3
    est.point_class = cls

    L, R = est.left, est.right
    if L and R and abs(np.degrees(L.angle - R.angle)) > prm.max_wall_mismatch_deg:
        est.note = f'sides point different ways ({np.degrees(L.angle - R.angle):+.0f} deg apart)'
    elif L and R:
        est.width = L.distance + R.distance
        est.offset = (L.intercept + R.intercept) / 2           # centre line at forward = 0
        w = np.array([L.inliers, R.inliers], float)
        est.heading = float(np.average([L.angle, R.angle], weights=w))
        est.valid = True
    elif (L or R) and last_width:
        wall = L or R
        sign = 1 if wall is L else -1
        est.offset = wall.intercept - sign * last_width / 2 * np.hypot(1, wall.slope)
        est.heading = wall.angle
        est.valid = True
        est.note = f'only {"left" if L else "right"} wall; using width {last_width:.2f} m'
    else:
        est.note = 'no walls found' if not (L or R) else 'one wall and no width yet'
    if not est.floor_fitted:
        est.note = (est.note + '; ' if est.note else '') + 'floor not found, using camera height/pitch'
    return est


class Steering:
    """Turns offset and heading into a steering command, with smoothing and limits.

    angular = k_offset * offset + k_heading * heading   (rad/s, + = left)
    """

    def __init__(self, k_offset=1.0, k_heading=1.5, max_angular=1.0, smoothing=0.5):
        self.k_offset, self.k_heading = k_offset, k_heading
        self.max_angular = max_angular
        self.smoothing = smoothing        # weight of the newest estimate (1 = no smoothing)
        self.offset = self.heading = None

    def reset(self):
        self.offset = self.heading = None

    def update(self, est):
        if not est.valid:
            return None
        a = self.smoothing
        self.offset = est.offset if self.offset is None else (1 - a) * self.offset + a * est.offset
        self.heading = est.heading if self.heading is None else (1 - a) * self.heading + a * est.heading
        cmd = self.k_offset * self.offset + self.k_heading * self.heading
        return float(np.clip(cmd, -self.max_angular, self.max_angular))
