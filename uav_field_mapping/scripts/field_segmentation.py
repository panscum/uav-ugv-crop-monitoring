"""
field_segmentation.py - crop / straw segmentation, crop beds, bed health and lanes.

No camera, flight controller or file handling here: everything works on an image
(a camera frame or a whole map) so the same code is used live (field_mapper.py),
offline (build_map.py) and in the tests.

Classes per pixel:
    CROP  green crop bed  -> occupied: the UGV must not drive there
    FREE  straw / soil    -> free: the UGV can drive there
    0     unknown         (too dark, the UGV itself, outside the image)

Bed health = 0.5 * green cover (fraction of the bed that is green)
           + 0.5 * greenness (mean VARI of its green pixels, scaled by vari_good)
It is a relative RGB indicator for ranking beds against each other, not an
agronomic measurement.
"""

import math

import cv2
import numpy as np

CROP, FREE = 1, 2

DEFAULTS = dict(
    seg_width=320,          # width frames are segmented at (speed vs detail)
    crop_hue_min=20,        # OpenCV hue (0-180): green crop is above this... (tuned 30 Nov 2026)
    crop_hue_max=90,        # ...and below this
    crop_sat_min=20,        # crop must be at least this saturated (pale green counts too)
    free_hue_max=20,        # straw/soil is below crop_hue_min (yellow/brown)
    min_val=35,             # ignore very dark pixels (deep shadow)
    row_smooth=0.15,        # along-row smoothing length, fraction of the frame width
    min_bed_frac=0.01,      # ignore crop beds smaller than this fraction of the frame
    lane_width=0.04,        # width of the priority strip next to a bed, fraction of the width
    lane_search=0.12,       # a lane is free ground with a bed directly beside it (across the
                            # rows) within this distance, fraction of the width
    vari_good=0.10,         # greenness (VARI) that counts as fully healthy (tune on your field)
    min_elong=1.8,          # beds/lanes must be at least this long:wide (rejects half-seen blobs)
    priority="unhealthy",   # "unhealthy": visit the worst beds first; "healthy": best first
    n_priority=1,           # how many beds get a priority strip
)


def add_args(parser, defaults=DEFAULTS):
    """Add every segmentation setting as a --command-line-option."""
    for k, v in defaults.items():
        if k == "priority":
            parser.add_argument("--priority", choices=["unhealthy", "healthy"], default=v,
                                help="which beds come first: least or most healthy")
        else:
            parser.add_argument("--" + k.replace("_", "-"), type=type(v), default=v)


# =============================================================================== per-pixel
class Segmenter:
    """Per-pixel class (CROP / FREE / 0) and a greenness index (VARI)."""

    def __init__(self, cfg):
        self.cfg = cfg

    def run(self, bgr):
        c = self.cfg
        blur = cv2.GaussianBlur(bgr, (5, 5), 0)
        hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)
        h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        lit = v >= c.min_val
        crop = lit & (h >= c.crop_hue_min) & (h <= c.crop_hue_max) & (s >= c.crop_sat_min)
        free = lit & ~crop & ((h < c.free_hue_max) | (h > 160) | (s < c.crop_sat_min))
        labels = np.zeros(h.shape, np.uint8)
        labels[crop] = CROP
        labels[free] = FREE
        # VARI = (G - R) / (G + R - B): an RGB-only vegetation index, higher = greener
        b, g, r = [x.astype(np.float32) for x in cv2.split(blur)]
        vari = np.clip((g - r) / np.maximum(g + r - b, 1.0), -1, 1)
        return labels, vari


# =============================================================================== helpers
def line_kernel(length, angle_deg):
    """Normalised line-shaped kernel pointing along angle_deg (image coordinates)."""
    L = max(3, int(length) | 1)
    k = np.zeros((L, L), np.float32)
    c = L // 2
    dx, dy = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    cv2.line(k, (int(round(c - dx * c)), int(round(c - dy * c))),
             (int(round(c + dx * c)), int(round(c + dy * c))), 1.0, 1)
    return k / k.sum()


def row_direction(crop_f):
    """Dominant direction of the bed stripes in degrees (0 = image x axis, clockwise
    positive because image y points down) and how stripy the image is (0..1)."""
    sm = cv2.GaussianBlur(crop_f, (0, 0), 3)
    gx = cv2.Sobel(sm, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(sm, cv2.CV_32F, 0, 1, ksize=3)
    jxx, jyy, jxy = float((gx * gx).sum()), float((gy * gy).sum()), float((gx * gy).sum())
    grad = 0.5 * math.degrees(math.atan2(2 * jxy, jxx - jyy))   # across the stripes
    coherence = math.hypot(jxx - jyy, 2 * jxy) / max(jxx + jyy, 1e-6)
    return (grad + 90.0) % 180.0, coherence


def principal_axis(mask):
    """Centre, unit direction, end points and width of a blob (pixel coords x, y)."""
    ys, xs = np.nonzero(mask)
    pts = np.column_stack([xs, ys]).astype(np.float64)
    c = pts.mean(0)
    d = pts - c
    cov = d.T @ d / max(len(pts) - 1, 1)
    w, v = np.linalg.eigh(cov)
    axis = v[:, 1]                           # largest eigenvalue = long axis
    t = d @ axis
    n = d @ v[:, 0]
    p0, p1 = c + t.min() * axis, c + t.max() * axis
    return c, axis, p0, p1, float(np.percentile(n, 95) - np.percentile(n, 5))


def split_parallel(lab, n, angle_deg, sigma_px=2.0, dip=0.5):
    """Split components that are several parallel beds joined together (at their ends, or
    where neighbouring survey passes don't line up). Across the rows, a merged blob shows
    one peak of crop per bed with a dip at each straw lane; cut it at the dips."""
    a = math.radians(angle_deg)
    out = np.zeros_like(lab)
    nxt = 1
    for i in range(1, n):
        ys, xs = np.nonzero(lab == i)
        if len(xs) == 0:
            continue
        s = -xs * math.sin(a) + ys * math.cos(a)          # position across the rows (px)
        s0 = s.min()
        hist = np.bincount(np.round(s - s0).astype(int)).astype(np.float32)
        hist = cv2.GaussianBlur(hist.reshape(1, -1), (0, 0), sigma_px).ravel()
        peaks = [j for j in range(1, len(hist) - 1)
                 if hist[j] >= hist[j - 1] and hist[j] > hist[j + 1] and hist[j] > 0.2 * hist.max()]
        cuts = []
        for p0, p1 in zip(peaks, peaks[1:]):
            v = p0 + int(np.argmin(hist[p0:p1 + 1]))
            if hist[v] < dip * min(hist[p0], hist[p1]):
                cuts.append(v + s0)
        part = np.searchsorted(np.array(cuts), s) if cuts else np.zeros(len(s), int)
        out[ys, xs] = nxt + part
        nxt += len(cuts) + 1
    return out, nxt


def health_color(hv):
    """0 -> red, 0.5 -> yellow, 1 -> green (BGR)."""
    hv = float(np.clip(hv, 0, 1))
    if hv < 0.5:
        return (0, int(510 * hv), 255)
    return (0, 255, int(255 * (1 - hv) * 2))


# =============================================================================== beds
class BedAnalyzer:
    """Turns a CROP/FREE label image into beds, health scores, lanes and priority strips.

    Sizes default to fractions of the image width (camera frames). For a metric map,
    pass them in pixels: kernel_px (along-row smoothing), lane_px (priority strip width)
    and min_area_px (smallest bed), lane_search_px (how far beside a bed a lane reaches)."""

    def __init__(self, cfg):
        self.cfg = cfg

    def run(self, labels, vari, valid=None, angle=None, max_width=160,
            kernel_px=None, lane_px=None, min_area_px=None, lane_search_px=None):
        H0, W0 = labels.shape
        f = min(1.0, max_width / float(W0))
        if f >= 1.0:
            return self._run(labels, vari, valid, angle, kernel_px, lane_px, min_area_px, lane_search_px)
        # analyse a smaller copy for speed; results come back at full size
        sz = (max(1, int(round(W0 * f))), max(1, int(round(H0 * f))))
        labels_s = cv2.resize(labels, sz, interpolation=cv2.INTER_NEAREST)
        vari_s = cv2.resize(vari, sz, interpolation=cv2.INTER_AREA)
        valid_s = None if valid is None else cv2.resize(valid.astype(np.uint8), sz,
                                                        interpolation=cv2.INTER_NEAREST) > 0
        sc = lambda v: None if v is None else v * f
        res = self._run(labels_s, vari_s, valid_s, angle, sc(kernel_px), sc(lane_px),
                        None if min_area_px is None else min_area_px * f * f, sc(lane_search_px))
        up = lambda a: cv2.resize(a, (W0, H0), interpolation=cv2.INTER_NEAREST)
        res["bed_labels"] = up(res["bed_labels"].astype(np.uint16)).astype(np.int32)
        res["lane_labels"] = up(res["lane_labels"].astype(np.uint16)).astype(np.int32)
        res["lane"] = up(res["lane"])
        res["target"] = up(res["target"])
        for item in res["beds"] + res["lanes"]:
            for k in ("cx", "cy", "width"):
                item[k] = round(item[k] / f, 1)
            for k in ("p0", "p1"):
                item[k] = [round(v / f, 1) for v in item[k]]
            item["area"] = int(item["area"] / (f * f))
        return res

    def _run(self, labels, vari, valid, angle, kernel_px, lane_px, min_area_px, lane_search_px=None):
        c = self.cfg
        H, W = labels.shape
        crop = (labels == CROP).astype(np.float32)
        free = (labels == FREE).astype(np.float32)
        seen = ((labels > 0) if valid is None else valid).astype(np.float32)
        coh = 1.0
        if angle is None:
            angle, coh = row_direction(crop)
        k = line_kernel(kernel_px if kernel_px else c.row_smooth * W, angle)
        k = np.maximum(k, cv2.GaussianBlur(k, (3, 3), 0))
        k /= k.sum()
        cs = cv2.filter2D(crop * seen, -1, k, borderType=cv2.BORDER_REFLECT)
        fs = cv2.filter2D(free * seen, -1, k, borderType=cv2.BORDER_REFLECT)
        ss = cv2.filter2D(seen, -1, k, borderType=cv2.BORDER_REFLECT)
        ok = ss > 0.3
        crop_frac = np.where(ok, cs / np.maximum(ss, 1e-6), 0)
        free_frac = np.where(ok, fs / np.maximum(ss, 1e-6), 0)
        bed = ((crop_frac > 0.5) & ok).astype(np.uint8)
        bed = cv2.morphologyEx(bed, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        if min_area_px is None:
            min_area_px = c.min_bed_frac * float((seen > 0).sum())
        ls = lane_search_px if lane_search_px else c.lane_search * W
        # beds are long along the rows; cut thin links between bed ends (headlands, turns)
        along = (line_kernel(max(5, 0.5 * ls), angle) > 0).astype(np.uint8)
        bed = cv2.morphologyEx(bed, cv2.MORPH_OPEN, along)
        # fill small holes in beds (patchy, sparse plants) so the lanes on either side
        # of a bed don't join up through them
        holes = (1 - bed).astype(np.uint8)
        nh, hlab, hst, _ = cv2.connectedComponentsWithStats(holes, 4)
        for i in range(1, nh):
            x, y, w, h, a = hst[i]
            touches_edge = x == 0 or y == 0 or x + w >= W or y + h >= H
            if not touches_edge and a < 0.5 * max(min_area_px, 8):
                bed[hlab == i] = 1
        # free ground counts as a lane only where a bed lies directly beside it (across the
        # rows), so the open headlands at the bed ends don't join every lane into one
        across = (line_kernel(2 * ls + 1, angle + 90.0) > 0).astype(np.uint8)
        beside_bed = cv2.dilate(bed, across) > 0
        lane = ((free_frac >= 0.5) & ok & (bed == 0) & beside_bed).astype(np.uint8)
        # lanes are long along the rows; remove thin bridges that wrap around bed ends
        lane = cv2.morphologyEx(lane, cv2.MORPH_OPEN, along)

        # ---- beds
        n, lab, st, _ = cv2.connectedComponentsWithStats(bed, 8)
        lab, n = split_parallel(lab, n, angle, sigma_px=max(1.0, 0.1 * ls))
        st = np.zeros((n, 5), np.int64)
        st[:, cv2.CC_STAT_AREA] = np.bincount(lab.ravel(), minlength=n)[:n]
        beds = []
        for i in range(1, n):
            area = st[i, cv2.CC_STAT_AREA]
            if area < max(min_area_px, 8):
                continue
            m = lab == i
            cen, axis, p0, p1, width = principal_axis(m)
            elong = math.hypot(*(p1 - p0)) / max(width, 1.0)
            if elong < c.min_elong:
                continue
            cover = float(crop[m].mean())
            cm = m & (crop > 0)
            vari_mean = float(vari[cm].mean()) if cm.any() else 0.0
            health = 0.5 * cover + 0.5 * float(np.clip(vari_mean / c.vari_good, 0, 1))
            beds.append(dict(id=i, area=int(area), cx=round(float(cen[0]), 1), cy=round(float(cen[1]), 1),
                             p0=[round(float(v), 1) for v in p0], p1=[round(float(v), 1) for v in p1],
                             width=round(width, 1), cover=round(cover, 3), vari=round(vari_mean, 3),
                             health=round(health, 3), elong=round(elong, 1)))
        beds.sort(key=lambda b: b["health"], reverse=(c.priority == "healthy"))
        for r, b in enumerate(beds):
            b["priority_rank"] = r + 1
        rank = {b["id"]: b["priority_rank"] for b in beds}

        # ---- lanes: the straw strips the UGV drives along, and which beds they border
        nl, llab, lst, _ = cv2.connectedComponentsWithStats(lane, 8)
        lanes = []
        lane_labels = np.zeros_like(llab)
        grow = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        for i in range(1, nl):
            area = lst[i, cv2.CC_STAT_AREA]
            if area < max(0.25 * min_area_px, 8):
                continue
            m = llab == i
            cen, axis, p0, p1, width = principal_axis(m)
            elong = math.hypot(*(p1 - p0)) / max(width, 1.0)
            if elong < c.min_elong:
                continue
            touch = cv2.dilate(m.astype(np.uint8), grow) > 0
            nb = sorted({int(x) for x in np.unique(lab[touch]) if int(x) in rank}, key=lambda x: rank[x])
            lane_labels[m] = len(lanes) + 1
            lanes.append(dict(id=len(lanes) + 1, area=int(area), cx=round(float(cen[0]), 1),
                              cy=round(float(cen[1]), 1),
                              p0=[round(float(v), 1) for v in p0], p1=[round(float(v), 1) for v in p1],
                              width=round(width, 1), elong=round(elong, 1),
                              beds=nb, best_bed_rank=min([rank[x] for x in nb], default=None)))
        lanes.sort(key=lambda L: (L["best_bed_rank"] is None, L["best_bed_rank"] or 0))
        for r, L in enumerate(lanes):
            L["priority_rank"] = r + 1

        # ---- priority strip: the free cells right next to the chosen beds
        lw = max(3, int(lane_px if lane_px else c.lane_width * W))
        target = np.zeros((H, W), np.uint8)
        for b in beds[:c.n_priority]:
            m = (lab == b["id"]).astype(np.uint8)
            ring = cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * lw + 1, 2 * lw + 1)))
            target |= ((ring > 0) & (lane > 0)).astype(np.uint8)
        return dict(angle=angle, coherence=coh, bed_labels=lab, beds=beds, lane=lane,
                    lane_labels=lane_labels, lanes=lanes, target=target, crop_frac=crop_frac)
