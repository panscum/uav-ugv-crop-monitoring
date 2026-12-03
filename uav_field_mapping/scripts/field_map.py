"""
field_map.py - turning segmented frames into one field map, and saving it.

Two ways to place frames on the map:

  GroundMap    uses the drone's pose (flight controller position + attitude, as logged
               by ugv_localizer.py) to project every frame onto the ground. The map is in
               METRES in the same takeoff/EKF frame as the UGV position fixes, so the UGV
               can use it directly. This is the one the mission uses (build_map.py).

  StitchedMap  lines frames up with each other by image matching (ORB features). Needs no
               flight controller, but the map is in map cells relative to the first frame
               and slowly drifts. Used by field_mapper.py for tests without the FC.

write_package() saves a GroundMap as the map package the UGV receives (see MAP_FORMAT.md).

Map grid convention (GroundMap and the package): north up, east right.
    cell (row r, col c) centre:  north = north_max - (r + 0.5) * res
                                 east  = east_min  + (c + 0.5) * res
"""

import hashlib
import json
import math
import os
import time

import cv2
import numpy as np

from field_segmentation import CROP, FREE, health_color

PACKAGE_VERSION = 1


# =============================================================================== camera
class SegCamera:
    """Camera intrinsics scaled to the segmentation resolution, with cached undistortion
    maps so each label image can be undistorted once and then treated as a pinhole."""

    def __init__(self, K, D, full_size, seg_size):
        W, H = full_size
        w, h = seg_size
        self.K = np.array(K, float).copy()
        self.K[0] *= w / float(W)
        self.K[1] *= h / float(H)
        self.D = np.array(D, float).ravel()
        self.size = (w, h)
        self.Kinv = np.linalg.inv(self.K)
        self.map1, self.map2 = cv2.initUndistortRectifyMap(self.K, self.D, None, self.K,
                                                           self.size, cv2.CV_16SC2)

    def undistort(self, img, nearest=True):
        return cv2.remap(img, self.map1, self.map2,
                         cv2.INTER_NEAREST if nearest else cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)


def ground_points(cam, R_nc, p_cam, ground_d, px):
    """Undistorted pixels (N,2) -> points on the ground plane z_down = ground_d (N,2: n, e).
    Returns None if any ray misses the ground."""
    rays = (cam.Kinv @ np.column_stack([px, np.ones(len(px))]).T).T
    rays_n = (R_nc @ rays.T).T
    if np.any(rays_n[:, 2] < 0.05):
        return None
    t = (ground_d - p_cam[2]) / rays_n[:, 2]
    if np.any(t <= 0):
        return None
    pts = p_cam[None, :] + t[:, None] * rays_n
    return pts[:, :2]


def centre_weight(size, edge_trim):
    """Per-pixel weight: 1 in the middle of the image, falling to 0.3 at the edges,
    0 in a thin border. Seams between frames then favour the sharpest, least
    distorted part of each frame."""
    w, h = size
    x = np.linspace(-1, 1, w)[None, :]
    y = np.linspace(-1, 1, h)[:, None]
    r2 = (x ** 2 + y ** 2) / 2.0
    wgt = (1.0 - 0.7 * r2).astype(np.float32)
    bx, by = int(edge_trim * w), int(edge_trim * h)
    if bx:
        wgt[:, :bx] = 0
        wgt[:, -bx:] = 0
    if by:
        wgt[:by] = 0
        wgt[-by:] = 0
    return wgt


# =============================================================================== metric map
class GroundMap:
    """Accumulates segmented frames on a metric grid using the drone's pose."""

    def __init__(self, north_min, north_max, east_min, east_max, res):
        self.res = float(res)
        self.north_max = float(north_max)
        self.east_min = float(east_min)
        self.rows = int(math.ceil((north_max - north_min) / res))
        self.cols = int(math.ceil((east_max - east_min) / res))
        shape = (self.rows, self.cols)
        self.seen = np.zeros(shape, np.float32)
        self.crop = np.zeros(shape, np.float32)
        self.free = np.zeros(shape, np.float32)
        self.vari = np.zeros(shape, np.float32)
        self.frames_used = 0

    # --- coordinates
    def ne_to_cell(self, n, e):
        """(north, east) metres -> continuous (col, row); cell centres are whole numbers."""
        return (e - self.east_min) / self.res - 0.5, (self.north_max - n) / self.res - 0.5

    def cell_to_ne(self, col, row):
        return self.north_max - (row + 0.5) * self.res, self.east_min + (col + 0.5) * self.res

    # --- adding one frame
    def footprint(self, cam, R_nc, p_cam, ground_d):
        """(homography, slices) placing an undistorted segmentation image on the map."""
        w, h = cam.size
        m = 2.0
        src = np.float32([[m, m], [w - 1 - m, m], [w - 1 - m, h - 1 - m], [m, h - 1 - m]])
        g = ground_points(cam, R_nc, p_cam, ground_d, src)
        if g is None:
            return None
        dst = np.float32([self.ne_to_cell(n, e) for n, e in g])
        x0, y0 = np.floor(dst.min(0)).astype(int)
        x1, y1 = np.ceil(dst.max(0)).astype(int) + 1
        x0, y0, x1, y1 = max(0, x0), max(0, y0), min(self.cols, x1), min(self.rows, y1)
        if x1 - x0 < 2 or y1 - y0 < 2:
            return None
        Hm = cv2.getPerspectiveTransform(src, dst - np.float32([x0, y0]))
        return Hm, (slice(y0, y1), slice(x0, x1))

    def integrate(self, cam, labels, vari, weight, R_nc, p_cam, ground_d):
        """labels/vari/weight are at the segmentation size and still distorted."""
        fp = self.footprint(cam, R_nc, p_cam, ground_d)
        if fp is None:
            return False
        Hm, sl = fp
        size = (sl[1].stop - sl[1].start, sl[0].stop - sl[0].start)
        warp = lambda a, flag: cv2.warpPerspective(a, Hm, size, flags=flag,
                                                   borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        lw = warp(cam.undistort(labels), cv2.INTER_NEAREST)
        vw = warp(cam.undistort(vari, nearest=False), cv2.INTER_LINEAR)
        ww = warp(cam.undistort(weight, nearest=False), cv2.INTER_LINEAR) * (lw > 0)
        self.seen[sl] += ww
        self.crop[sl] += ww * (lw == CROP)
        self.free[sl] += ww * (lw == FREE)
        self.vari[sl] += ww * (lw == CROP) * vw
        self.frames_used += 1
        return True

    # --- results
    def labels(self, min_seen=0.3):
        """CROP / FREE / 0 per cell, and the mean VARI of crop in each cell."""
        lab = np.zeros(self.seen.shape, np.uint8)
        s = self.seen >= min_seen
        pc = self.crop / np.maximum(self.seen, 1e-6)
        lab[s & (pc >= 0.5)] = CROP
        lab[s & (pc < 0.5) & (self.free > 0)] = FREE
        vari = self.vari / np.maximum(self.crop, 1e-6)
        return lab, vari, s


# =============================================================================== stitched map
class StitchedMap:
    """Stitches frames into one map with ORB features + keyframes (no GPS needed)."""

    def __init__(self, map_size, map_scale, seg_shape):
        N = map_size
        self.map_scale = map_scale
        self.seen = np.zeros((N, N), np.float32)
        self.crop = np.zeros((N, N), np.float32)
        self.free = np.zeros((N, N), np.float32)
        self.vari = np.zeros((N, N), np.float32)
        self.orb = cv2.ORB_create(nfeatures=700, fastThreshold=10)
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.key = None           # (keypoints xy, descriptors, T_map_key)
        self.T = None             # current frame -> map (2x3)
        self.lost = 0
        self.track = []
        self.ok = False
        self.bbox = None
        self.analysis = None
        h, w = seg_shape
        s = map_scale
        self.T0 = np.array([[s, 0, N / 2 - s * w / 2], [0, s, N / 2 - s * h / 2]], np.float64)

    @staticmethod
    def compose(A, B):          # A o B for 2x3 affines
        A3 = np.vstack([A, [0, 0, 1]])
        B3 = np.vstack([B, [0, 0, 1]])
        return (A3 @ B3)[:2]

    def register(self, gray, mask):
        kp, des = self.orb.detectAndCompute(gray, mask)
        if des is None or len(kp) < 30:
            self.lost += 1
            self.ok = False
            return False
        pts = np.float32([k.pt for k in kp])
        if self.key is None:
            self.T = self.T0.copy()
            self.key = (pts, des, self.T.copy())
            self.ok = True
            return True
        kpts, kdes, Tk = self.key
        good = [m[0] for m in self.bf.knnMatch(des, kdes, k=2)
                if len(m) == 2 and m[0].distance < 0.8 * m[1].distance]
        A, inl = None, None
        if len(good) >= 12:
            src = pts[[m.queryIdx for m in good]]
            dst = kpts[[m.trainIdx for m in good]]
            A, inl = cv2.estimateAffinePartial2D(src, dst, method=cv2.RANSAC,
                                                 ransacReprojThreshold=3.0, maxIters=1000)
        n_in = int(inl.sum()) if inl is not None else 0
        if A is None or n_in < 15:
            self.lost += 1
            self.ok = False
            if self.lost > 60 and self.T is not None:
                self.key = (pts, des, self.T.copy())      # lost for ~4 s: restart from here
                self.lost = 0
            return False
        scale = math.hypot(A[0, 0], A[1, 0])
        if not (0.7 < scale < 1.4):
            self.lost += 1
            self.ok = False
            return False
        T_new = self.compose(Tk, A)
        # sanity check: between two frames the drone can't turn a lot or jump far.
        # Repetitive crop rows can otherwise match onto the neighbouring bed.
        h, w = gray.shape
        if self.T is not None and self.lost < 60:
            c = np.array([w / 2, h / 2, 1.0])
            jump = np.linalg.norm(T_new @ c - self.T @ c) / self.map_scale
            dang = math.degrees(math.atan2(T_new[1, 0], T_new[0, 0]) -
                                math.atan2(self.T[1, 0], self.T[0, 0]))
            dang = (dang + 180) % 360 - 180
            if jump > 0.15 * w * (1 + 0.2 * self.lost) or abs(dang) > 15 + 2 * self.lost:
                self.lost += 1
                self.ok = False
                return False
        self.T = T_new
        self.lost = 0
        self.ok = True
        moved = math.hypot(A[0, 2] + (A[0, 0] - 1) * w / 2 + A[0, 1] * h / 2,
                           A[1, 2] + A[1, 0] * w / 2 + (A[1, 1] - 1) * h / 2)
        rot = abs(math.degrees(math.atan2(A[1, 0], A[0, 0])))
        if moved > 0.2 * w or rot > 10 or abs(scale - 1) > 0.12 or n_in < 60:
            self.key = (pts, des, self.T.copy())
        return True

    def integrate(self, labels, vari, valid):
        if not self.ok:
            return
        N = self.seen.shape[0]
        h, w = labels.shape
        corners = np.float32([[0, 0], [w, 0], [w, h], [0, h]]).reshape(-1, 1, 2)
        mc = cv2.transform(corners, self.T).reshape(-1, 2)
        x0, y0 = np.floor(mc.min(0)).astype(int)
        x1, y1 = np.ceil(mc.max(0)).astype(int) + 1
        x0, y0, x1, y1 = max(0, x0), max(0, y0), min(N, x1), min(N, y1)
        if x1 - x0 < 2 or y1 - y0 < 2:
            return
        T = self.T.copy()
        T[0, 2] -= x0
        T[1, 2] -= y0
        size = (x1 - x0, y1 - y0)
        wa = lambda a: cv2.warpAffine(a, T, size, flags=cv2.INTER_NEAREST)
        v = wa(valid.astype(np.float32))
        cr = wa((labels == CROP).astype(np.float32))
        fr = wa((labels == FREE).astype(np.float32))
        va = wa(vari * (labels == CROP))
        self.bbox = [min(self.bbox[0], x0), min(self.bbox[1], y0),
                     max(self.bbox[2], x1), max(self.bbox[3], y1)] if self.bbox else [x0, y0, x1, y1]
        sl = (slice(y0, y1), slice(x0, x1))
        self.seen[sl] += v
        self.crop[sl] += cr * v
        self.free[sl] += fr * v
        self.vari[sl] += va * v

    def to_map(self, x, y):
        p = self.T @ np.array([x, y, 1.0])
        return float(p[0]), float(p[1])

    def labels_map(self):
        lab = np.zeros(self.seen.shape, np.uint8)
        seen = np.zeros(self.seen.shape, bool)
        if not self.bbox:
            return lab, seen
        x0, y0, x1, y1 = self.bbox
        sl = (slice(y0, y1), slice(x0, x1))
        s = self.seen[sl]
        sn = s >= 1
        pc = self.crop[sl] / np.maximum(s, 1e-6)
        l = np.zeros(s.shape, np.uint8)
        l[sn & (pc >= 0.5)] = CROP
        l[sn & (pc < 0.5) & (self.free[sl] > 0)] = FREE
        lab[sl] = l
        seen[sl] = sn
        return lab, seen

    def analyse(self, analyzer):
        """Bed / health / priority analysis on the whole map seen so far."""
        lab, seen = self.labels_map()
        ys, xs = np.where(seen)
        if len(xs) < 500:
            return None
        pad = 5
        y0, y1 = max(0, ys.min() - pad), min(lab.shape[0], ys.max() + pad)
        x0, x1 = max(0, xs.min() - pad), min(lab.shape[1], xs.max() + pad)
        sub = lab[y0:y1, x0:x1]
        vsub = self.vari[y0:y1, x0:x1] / np.maximum(self.crop[y0:y1, x0:x1], 1e-6)
        f = min(1.0, 500.0 / max(sub.shape))        # analyse at most ~500 px wide
        if f < 1:
            sub = cv2.resize(sub, None, fx=f, fy=f, interpolation=cv2.INTER_NEAREST)
            vsub = cv2.resize(vsub, None, fx=f, fy=f, interpolation=cv2.INTER_NEAREST)
        res = analyzer.run(sub, vsub, valid=(sub > 0), max_width=10 ** 9)
        res.update(x0=x0, y0=y0, f=f)
        self.analysis = res
        return res

    def render(self, size):
        """Occupancy image of the seen area: white free, dark green crop, grey unknown,
        beds outlined by health, yellow priority strip, blue car track."""
        out = np.full((size, size, 3), 110, np.uint8)
        if not self.bbox:
            return out
        N = self.seen.shape[0]
        m = 40
        x0, y0 = max(0, self.bbox[0] - m), max(0, self.bbox[1] - m)
        x1, y1 = min(N, self.bbox[2] + m), min(N, self.bbox[3] + m)
        side = max(x1 - x0, y1 - y0)
        cx, cy = (x0 + x1) // 2, (y0 + y1) // 2
        x0 = int(np.clip(cx - side // 2, 0, max(0, N - side)))
        y0 = int(np.clip(cy - side // 2, 0, max(0, N - side)))
        x1, y1 = min(N, x0 + side), min(N, y0 + side)
        win = (slice(y0, y1), slice(x0, x1))
        s = self.seen[win]
        pc = self.crop[win] / np.maximum(s, 1e-6)
        img = np.full(s.shape + (3,), 110, np.uint8)
        img[(s >= 1) & (pc < 0.5) & (self.free[win] > 0)] = (255, 255, 255)
        img[(s >= 1) & (pc >= 0.5)] = (40, 120, 30)
        a = self.analysis

        def to_win(mx, my):
            return int(mx - x0), int(my - y0)

        if a is not None:
            ax0, ay0, f = a["x0"], a["y0"], a["f"]
            hh, ww = a["bed_labels"].shape
            bw, bh = int(round(ww / f)), int(round(hh / f))
            big_t = cv2.resize(a["target"], (bw, bh), interpolation=cv2.INTER_NEAREST)
            big_b = cv2.resize(a["bed_labels"].astype(np.uint16), (bw, bh), interpolation=cv2.INTER_NEAREST)
            ox, oy = ax0 - x0, ay0 - y0
            sx0, sy0, dx0, dy0 = max(0, -ox), max(0, -oy), max(0, ox), max(0, oy)
            w_ = min(bw - sx0, img.shape[1] - dx0)
            h_ = min(bh - sy0, img.shape[0] - dy0)
            if w_ > 0 and h_ > 0:
                t = big_t[sy0:sy0 + h_, sx0:sx0 + w_]
                bl = big_b[sy0:sy0 + h_, sx0:sx0 + w_]
                region = img[dy0:dy0 + h_, dx0:dx0 + w_]
                region[t > 0] = (0, 230, 255)
                for b in a["beds"]:
                    cnts, _ = cv2.findContours((bl == b["id"]).astype(np.uint8), cv2.RETR_EXTERNAL,
                                               cv2.CHAIN_APPROX_SIMPLE)
                    cv2.drawContours(region, cnts, -1, health_color(b["health"]), max(2, side // 250))
        tr = [to_win(*p) for p in self.track]
        for i in range(1, len(tr)):
            cv2.line(img, tr[i - 1], tr[i], (255, 80, 0), max(2, side // 300))
        if tr:
            cv2.circle(img, tr[-1], max(5, side // 80), (0, 0, 255), -1)
        sc = size / float(max(img.shape[:2]))
        r = cv2.resize(img, (max(1, int(img.shape[1] * sc)), max(1, int(img.shape[0] * sc))),
                       interpolation=cv2.INTER_NEAREST)
        out[:r.shape[0], :r.shape[1]] = r
        if a is not None:
            for b in a["beds"][:6]:
                px, py = to_win(b["cx"] / a["f"] + a["x0"], b["cy"] / a["f"] + a["y0"])
                px, py = int(px * sc), int(py * sc)
                if 0 <= px < size and 0 <= py < size:
                    label = "#%d %.0f%%" % (b["priority_rank"], 100 * b["health"])
                    cv2.putText(out, label, (px - 25, py), 0, 0.45, (0, 0, 0), 3)
                    cv2.putText(out, label, (px - 25, py), 0, 0.45, (255, 255, 255), 1)
        cv2.rectangle(out, (0, 0), (size, 24), (40, 40, 40), -1)
        cv2.putText(out, "STITCHED MAP  white=straw  green=crop  yellow=priority", (6, 16), 0, 0.42,
                    (255, 255, 255), 1)
        return out

    def save(self, folder):
        """Image-stitched results (map cells, not metres)."""
        lab, seen = self.labels_map()
        occ = np.full(lab.shape, -1, np.int8)
        occ[lab == FREE] = 0
        occ[lab == CROP] = 1
        np.save(os.path.join(folder, "occupancy.npy"), occ)
        cv2.imwrite(os.path.join(folder, "global_map.png"), self.render(1000))
        beds = []
        a = self.analysis
        if a is not None:
            for b in a["beds"]:
                bb = dict(b)
                bb["map_x"] = round(b["cx"] / a["f"] + a["x0"], 1)
                bb["map_y"] = round(b["cy"] / a["f"] + a["y0"], 1)
                beds.append(bb)
        with open(os.path.join(folder, "beds.json"), "w") as fh:
            json.dump(dict(saved=time.time(), note="stitched map: positions in map cells, not metres; "
                                                   "-1 unknown, 0 free, 1 crop",
                           beds=beds, car_track=self.track[-2000:]), fh, indent=1)


# =============================================================================== package
def _sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def render_ground_map(gm, lab, analysis, track=(), ugv=(), size=1200):
    """Preview of a GroundMap: north up, scale bar, origin, beds by health, lanes."""
    img = np.full(lab.shape + (3,), 150, np.uint8)
    img[lab == FREE] = (255, 255, 255)
    img[lab == CROP] = (40, 120, 30)
    if analysis is not None:
        img[analysis["target"] > 0] = (0, 230, 255)
        for b in analysis["beds"]:
            cnts, _ = cv2.findContours((analysis["bed_labels"] == b["id"]).astype(np.uint8),
                                       cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(img, cnts, -1, health_color(b["health"]), 2)
    sc = size / float(max(img.shape[:2]))
    img = cv2.resize(img, (max(1, int(img.shape[1] * sc)), max(1, int(img.shape[0] * sc))),
                     interpolation=cv2.INTER_NEAREST)
    to_px = lambda n, e: tuple(int(round((v + 0.5) * sc)) for v in gm.ne_to_cell(n, e))

    if analysis is not None:
        for L in analysis["lanes"]:
            p0 = tuple(int((v + 0.5) * sc) for v in L["p0"])
            p1 = tuple(int((v + 0.5) * sc) for v in L["p1"])
            cv2.line(img, p0, p1, (200, 120, 0), 1)
            mid = ((p0[0] + p1[0]) // 2, (p0[1] + p1[1]) // 2)
            cv2.putText(img, "L%d" % L["priority_rank"], (mid[0] + 3, mid[1]), 0, 0.4, (200, 120, 0), 1)
        for b in analysis["beds"]:
            px, py = int((b["cx"] + 0.5) * sc), int((b["cy"] + 0.5) * sc)
            t = "#%d %.0f%%" % (b["priority_rank"], 100 * b["health"])
            cv2.putText(img, t, (px - 28, py), 0, 0.5, (0, 0, 0), 3)
            cv2.putText(img, t, (px - 28, py), 0, 0.5, (255, 255, 255), 1)
    pts = [to_px(n, e) for n, e in track]
    for i in range(1, len(pts)):
        cv2.line(img, pts[i - 1], pts[i], (180, 80, 160), 1)
    for n, e in ugv:
        cv2.circle(img, to_px(n, e), 4, (0, 0, 255), -1)
    o = to_px(0.0, 0.0)
    if 0 <= o[0] < img.shape[1] and 0 <= o[1] < img.shape[0]:
        cv2.drawMarker(img, o, (255, 0, 0), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(img, "origin", (o[0] + 6, o[1] - 6), 0, 0.45, (255, 0, 0), 1)
    # scale bar (5 m) and north arrow
    bar = int(round(5.0 / gm.res * sc))
    y = img.shape[0] - 15
    cv2.line(img, (15, y), (15 + bar, y), (0, 0, 0), 3)
    cv2.putText(img, "5 m", (15, y - 6), 0, 0.5, (0, 0, 0), 1)
    cv2.arrowedLine(img, (img.shape[1] - 25, 55), (img.shape[1] - 25, 20), (0, 0, 0), 2, tipLength=0.35)
    cv2.putText(img, "N", (img.shape[1] - 31, 72), 0, 0.5, (0, 0, 0), 1)
    return img


def ugv_start_from(dets, lanes):
    """Where the UGV was parked during the survey, from the drone's detections of it.

    dets: list of (north, east, plate_yaw_deg). Returns the map.json `ugv_start` entry, or None
    with fewer than 3 detections. The plate looks the same both ways round, so the heading is
    only known as an axis (0-180 deg); the UGV side picks the direction into its lane."""
    if len(dets) < 3:
        return None
    d = np.array(dets, float)
    # the main cluster: false detections elsewhere (white objects) must not pull the centre or
    # look like the car moving (1 Dec 2026: 1270 detections, a tight cluster plus stray ones)
    c = np.median(d[:, :2], axis=0)
    for _ in range(3):
        near = np.hypot(d[:, 0] - c[0], d[:, 1] - c[1]) < 0.75
        if near.sum() < 3:
            break
        c = np.median(d[near, :2], axis=0)
    near = np.hypot(d[:, 0] - c[0], d[:, 1] - c[1]) < 0.75
    if near.sum() < 3:
        near = np.ones(len(d), bool)
    spread = float(np.median(np.hypot(d[near, 0] - c[0], d[near, 1] - c[1])))
    ax = np.radians(2.0 * (d[near, 2] % 180.0))              # axis average: double the angle
    yaw = float(np.degrees(np.arctan2(np.sin(ax).mean(), np.cos(ax).mean())) / 2.0) % 180.0
    out = dict(centre_ne=[round(float(c[0]), 2), round(float(c[1]), 2)], plate_axis_deg=round(yaw, 1),
               detections=len(d), in_cluster=int(near.sum()), spread_m=round(spread, 2),
               moved=bool(spread > 0.5 or near.sum() < 5),   # 1 Dec: 50-65 % of detections were false ones elsewhere
               note="median of the drone's detections during the survey; heading is an axis (0-180 deg)")
    best = None
    for L in lanes:
        a, b = np.array(L["end_a_ne"], float), np.array(L["end_b_ne"], float)
        u = b - a
        length = float(np.linalg.norm(u))
        if length < 1e-6:
            continue
        u /= length
        rel = c - a
        along = float(rel @ u)
        across = float(rel @ np.array([u[1], -u[0]]))         # + = left of the a->b direction
        dist = abs(across) + max(0.0, -along, along - length)
        if best is None or dist < best[0]:
            best = (dist, L["id"], along, across, length)
    if best is not None:
        out.update(lane_id=best[1], lane_along_m=round(best[2], 2), lane_across_m=round(best[3], 2),
                   lane_distance_m=round(best[0], 2),
                   near_end="a" if best[2] < best[4] / 2 else "b")
    return out


def write_package(out_dir, gm, lab, vari, seen, analysis, meta, track=(), ugv=(), ugv_dets=()):
    """Save the map package for the UGV (format: MAP_FORMAT.md). Returns the summary dict."""
    os.makedirs(out_dir, exist_ok=True)
    res = gm.res
    rows, cols = lab.shape
    north_min = gm.north_max - rows * res
    east_max = gm.east_min + cols * res

    # 1. ROS occupancy image: black = crop (occupied), white = free, grey = unknown
    occ = np.full(lab.shape, 205, np.uint8)
    occ[lab == FREE] = 254
    occ[lab == CROP] = 0
    cv2.imwrite(os.path.join(out_dir, "occupancy.png"), occ)

    # 2. ROS map_server yaml. ROS maps are ENU (x east, y north); origin = lower-left corner.
    with open(os.path.join(out_dir, "map.yaml"), "w") as f:
        f.write("# ROS 2 map_server file (ENU: x = east, y = north, metres from the map origin).\n"
                "# The same map in the drone's NED takeoff frame is described in map.json.\n")
        f.write("image: occupancy.png\nmode: trinary\nresolution: %.4f\n" % res)
        f.write("origin: [%.3f, %.3f, 0.0]\n" % (gm.east_min, north_min))
        f.write("negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")

    # 3. per-cell data for planners that want more than occupancy
    health = np.where(lab == CROP, np.clip(vari, -1, 1), np.nan).astype(np.float32)
    np.savez_compressed(os.path.join(out_dir, "layers.npz"), labels=lab, vari=health,
                        seen=seen.astype(np.uint8),
                        bed_id=analysis["bed_labels"].astype(np.int16) if analysis else np.zeros_like(lab, np.int16),
                        lane_id=analysis["lane_labels"].astype(np.int16) if analysis else np.zeros_like(lab, np.int16),
                        priority=analysis["target"].astype(np.uint8) if analysis else np.zeros_like(lab))

    # 4. beds and lanes in metres
    def ne(col, row):
        n, e = gm.cell_to_ne(col, row)
        return [round(n, 2), round(e, 2)]

    def bearing(p0, p1):            # direction of a line in the map, degrees from north
        n0, e0 = gm.cell_to_ne(*p0)
        n1, e1 = gm.cell_to_ne(*p1)
        return round(math.degrees(math.atan2(e1 - e0, n1 - n0)) % 180.0, 1)

    beds, lanes = [], []
    if analysis is not None:
        for b in analysis["beds"]:
            beds.append(dict(id=b["id"], priority_rank=b["priority_rank"], health=b["health"],
                             cover=b["cover"], vari=b["vari"], centre_ne=ne(b["cx"], b["cy"]),
                             end_a_ne=ne(*b["p0"]), end_b_ne=ne(*b["p1"]),
                             bearing_deg=bearing(b["p0"], b["p1"]),
                             length_m=round(math.hypot(b["p1"][0] - b["p0"][0], b["p1"][1] - b["p0"][1]) * res, 2),
                             width_m=round(b["width"] * res, 2), area_m2=round(b["area"] * res * res, 2)))
        for L in analysis["lanes"]:
            lanes.append(dict(id=L["id"], priority_rank=L["priority_rank"], beds=L["beds"],
                              best_bed_rank=L["best_bed_rank"], centre_ne=ne(L["cx"], L["cy"]),
                              end_a_ne=ne(*L["p0"]), end_b_ne=ne(*L["p1"]),
                              bearing_deg=bearing(L["p0"], L["p1"]),
                              length_m=round(math.hypot(L["p1"][0] - L["p0"][0], L["p1"][1] - L["p0"][1]) * res, 2),
                              width_m=round(L["width"] * res, 2)))
    summary = dict(
        format="uav_field_mapping map package", version=PACKAGE_VERSION,
        created=time.strftime("%Y-%m-%d %H:%M:%S"),
        frame=dict(name="takeoff_ned", origin=meta.get("origin", "unknown"),
                   axes="north_m, east_m from the drone's origin (same frame as the UGV fixes)"),
        grid=dict(resolution_m=res, rows=rows, cols=cols, north_max=round(gm.north_max, 3),
                  north_min=round(north_min, 3), east_min=round(gm.east_min, 3), east_max=round(east_max, 3),
                  cell_centre="north = north_max - (row + 0.5) * res; east = east_min + (col + 0.5) * res"),
        stats=dict(cells_seen=int(seen.sum()), crop_m2=round(float((lab == CROP).sum()) * res * res, 1),
                   free_m2=round(float((lab == FREE).sum()) * res * res, 1)),
        priority=meta.get("priority", "unhealthy"),
        row_bearing_deg=(round((90.0 + analysis["angle"]) % 180.0, 1) if analysis else None),
        beds=beds, lanes=lanes, ugv_start=ugv_start_from(list(ugv_dets), lanes), source=meta)
    with open(os.path.join(out_dir, "map.json"), "w") as f:
        json.dump(summary, f, indent=1)

    cv2.imwrite(os.path.join(out_dir, "preview.png"), render_ground_map(gm, lab, analysis, track, ugv))

    # 5. checksums, written last
    files = ["map.json", "map.yaml", "occupancy.png", "layers.npz", "preview.png"]
    with open(os.path.join(out_dir, "MANIFEST.sha256"), "w") as f:
        for name in files:
            f.write("%s  %s\n" % (_sha256(os.path.join(out_dir, name)), name))
    return summary
