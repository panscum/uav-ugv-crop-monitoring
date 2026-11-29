"""Find a furrow between crop beds from depth AND colour together. No ROS.

The furrow is brown (straw, soil) and usually lower; the beds are green and/or higher.
Straw can fill the furrow so height alone is weak; sun and shadow make colour alone weak.
  1. the ground plane comes from depth, held near the gravity direction from the IMU
  2. every point gets a greenness (excess green) and a height above that plane
  3. both are averaged on a top-down grid ahead of the robot
  4. a strip "brown/low with green/high on BOTH sides" is searched for, over its position,
     direction and width; colour, height and both together are searched separately
  5. the result is only used if it is clear enough, and colour and height don't contradict
Coordinates: optical frame in (x right, y down, z forward); ground frame out (forward, left,
height). Signs as in corridor_geometry: offset > 0 the row centre is to the LEFT of the
robot, heading > 0 the row runs to the LEFT.
"""
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from corridor_geometry import ground_frame


@dataclass
class FusionParams:
    camera_height: float = 0.17      # m, used only until the ground has been seen
    camera_yaw_deg: float = 0.0      # if the camera points left (+) of straight ahead
    camera_left: float = 0.0         # m, camera left (+) of the robot's centre line
    near: float = 0.35               # m ahead, where the search starts
    far: float = 2.2                 # m ahead, where it ends
    side: float = 1.0                # m to each side
    cell: float = 0.04               # m, grid cell
    ground_tolerance: float = 0.04   # m
    ground_tilt_deg: float = 8.0     # the ground may slope this much from level
    min_points: int = 1500
    # the furrow
    width_min: float = 0.22          # m
    width_max: float = 0.60
    width_expected: float = 0.0      # m; 0 = unknown. Set it once measured.
    band: float = 0.24               # m of bed looked at on each side
    max_heading_deg: float = 24.0
    max_offset: float = 0.45
    # evidence
    green_split: float = 0.09        # excess green between straw (~0.0) and crop (~0.2)
    green_soft: float = 0.035
    height_soft: float = 0.025       # m
    min_contrast: float = 0.22       # bed minus furrow, on the weaker side (0..1)
    min_rows: float = 0.45           # share of the distance ahead that must support it
    allow_height_only: bool = False  # height alone finds 'furrows' in any clutter (seen in the lab)
    colour_contrast: float = 0.10    # colour must show at least this on both sides
    agree_m: float = 0.14            # colour and height may differ by this much
    agree_deg: float = 10.0
    # something standing in the way
    obstacle_height: float = 0.27    # m; a low camera sees only ~0.45 m up at 0.9 m ahead
    obstacle_half_width: float = 0.18
    obstacle_far: float = 1.4
    obstacle_share: float = 0.004    # of all the points


@dataclass
class Furrow:
    valid: bool = False
    offset: float = 0.0
    heading: float = 0.0             # rad
    width: float = 0.0
    left: float = float('nan')       # distance to the left / right edge, NaN if that side is unclear
    right: float = float('nan')
    contrast: float = 0.0            # weaker side, of what was used
    source: str = ''                 # 'both', 'colour' or 'height'
    note: str = ''
    grid: Optional[dict] = field(default=None, repr=False)
    up: Optional[np.ndarray] = field(default=None, repr=False)
    height_cam: float = 0.0
    by: dict = field(default_factory=dict)


def excess_green(rgb):
    s = rgb.astype(np.float32)
    return (2 * s[:, 1] - s[:, 0] - s[:, 2]) / (s.sum(1) + 1.0)


def depth_to_points(depth_m, K):
    """(H, W) metres -> (N, 3) points and the valid mask."""
    v, u = np.nonzero(depth_m > 0.1)
    z = depth_m[v, u]
    return np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])


def colour_points(pts, R, t, Kc, image_rgb):
    """Colour of each point: (N, 3) uint8 and a mask of those the colour camera sees."""
    q = pts @ R.T + t
    ok = q[:, 2] > 0.05
    u = np.full(len(q), -1.0)
    v = np.full(len(q), -1.0)
    u[ok] = q[ok, 0] / q[ok, 2] * Kc[0, 0] + Kc[0, 2]
    v[ok] = q[ok, 1] / q[ok, 2] * Kc[1, 1] + Kc[1, 2]
    h, w = image_rgb.shape[:2]
    ok &= (u >= 0) & (u < w - 1) & (v >= 0) & (v < h - 1)
    rgb = np.zeros((len(pts), 3), np.uint8)
    rgb[ok] = image_rgb[v[ok].astype(int), u[ok].astype(int)]
    return rgb, ok


def fit_ground(pts, up_gravity, prm, rng, last=None):
    """Ground plane (up, camera height) near level. Robust to straw and plants standing on it."""
    f = pts[:, 2]
    c = pts[(f > 0.25) & (f < 2.2) & (pts @ up_gravity < -0.04)]
    if len(c) < prm.min_points // 3:
        return None
    if len(c) > 2500:
        c = c[rng.choice(len(c), 2500, replace=False)]
    cos_max = np.cos(np.radians(prm.ground_tilt_deg))
    best, count = None, 0
    cands = [(up_gravity, prm.camera_height if last is None else last[1])] if last is None else [last]
    for _ in range(60):
        a, b, d = c[rng.choice(len(c), 3, replace=False)]
        n = np.cross(b - a, d - a)
        L = np.linalg.norm(n)
        if L < 1e-9:
            continue
        n = n / L if n @ up_gravity > 0 else -n / L
        if n @ up_gravity > cos_max:
            cands.append((n, -float(n @ a)))
    for n, h in cands:
        k = int((np.abs(c @ n + h) < prm.ground_tolerance).sum())
        if k > count:
            best, count = (n, h), k
    if best is None or count < 0.25 * len(c):
        return None
    n, h = best
    for _ in range(2):
        inl = c[np.abs(c @ n + h) < prm.ground_tolerance]
        ctr = inl.mean(0)
        _, _, vt = np.linalg.svd(inl - ctr, full_matrices=False)
        m = vt[2] if vt[2] @ up_gravity > 0 else -vt[2]
        if m @ up_gravity < cos_max:
            break
        n, h = m, -float(m @ ctr)
    return (n, h) if h > 0.05 else None


def _grid(f, l, prm, weights):
    nx = int((prm.far - prm.near) / prm.cell)
    ny = int(2 * prm.side / prm.cell)
    ix = ((f - prm.near) / prm.cell).astype(int)
    iy = ((l + prm.side) / prm.cell).astype(int)
    ok = (f >= prm.near) & (f < prm.far) & (np.abs(l) < prm.side) & (ix < nx) & (iy < ny)
    flat = ix[ok] * ny + iy[ok]
    n = np.bincount(flat, minlength=nx * ny).astype(np.float32)
    out = [np.bincount(flat, weights=w[ok], minlength=nx * ny) for w in weights]
    return n.reshape(nx, ny), [np.where(n > 0, o / np.maximum(n, 1), 0).reshape(nx, ny) for o in out]


def _search(bed, weight, prm, fc, lc, prior=None):
    """Best strip where 'bed' (0 furrow .. 1 bed) is low inside and high on both sides.

    bed, weight: (nx, ny) grids. Returns dict(offset, heading, width, contrast, left, right, rows)."""
    step = 0.02
    ng = int(round(2 * prm.side / step))
    w = weight
    offs = np.arange(-round(prm.max_offset / step), round(prm.max_offset / step) + 1) * step
    centre = np.rint((offs + prm.side) / step).astype(int)
    B, G = int(round(prm.band / step)), 1
    use = w > 0
    Wv, Sv = 0.5 * w[use], (0.5 * w * bed)[use]
    F = np.broadcast_to(fc[:, None], w.shape)[use]
    Y = np.broadcast_to(lc[None, :], w.shape)[use]
    lim = np.radians(prm.max_heading_deg)

    def profile(th):
        # a cell is two bins wide: half its weight goes to each, so nothing is rounded to one side
        j = np.rint((Y - np.tan(th) * F + prm.side) / step).astype(int)
        ok = (j >= 1) & (j < ng)
        W = np.bincount(j[ok] - 1, weights=Wv[ok], minlength=ng) + np.bincount(j[ok], weights=Wv[ok], minlength=ng)
        S = np.bincount(j[ok] - 1, weights=Sv[ok], minlength=ng) + np.bincount(j[ok], weights=Sv[ok], minlength=ng)
        return np.concatenate([[0], np.cumsum(W)]), np.concatenate([[0], np.cumsum(S)])

    def score(th, widths):
        cw, cs = profile(th)
        hw = np.rint(np.asarray(widths) / 2 / step).astype(int)[:, None]

        def mean(a, b):
            a, b = np.clip(a, 0, ng), np.clip(b, 0, ng)
            n = cw[b] - cw[a]
            return np.where(n > 0.5, (cs[b] - cs[a]) / np.maximum(n, 1e-6), np.nan)
        inside = mean(centre - hw + G, centre + hw - G)
        cl = mean(centre + hw, centre + hw + B) - inside
        cr = mean(centre - hw - B, centre - hw) - inside
        weaker = np.where(np.isnan(cl) | np.isnan(cr), -1.0, np.fmin(cl, cr))
        sc = weaker + 0.25 * np.nan_to_num(0.5 * (cl + cr))
        sc = sc - 0.03 * np.abs(offs) / prm.max_offset - 0.03 * abs(th) / lim
        if prm.width_expected > 0:
            sc = sc - 0.35 * np.abs(2 * step * hw - prm.width_expected)
        if prior is not None:
            sc = sc - 0.10 * np.minimum(np.abs(offs - prior[0]) / 0.2, 1) - 0.08 * min(abs(th - prior[1]) / 0.2, 1)
        return sc, weaker, cl, cr

    def look(heads, widths, best):
        for th in heads:
            if abs(th) > lim + 1e-9:
                continue
            sc, wk, cl, cr = score(th, widths)
            a, b = np.unravel_index(int(np.argmax(sc)), sc.shape)
            if best is None or sc[a, b] > best['score']:
                o = offs[b]
                if 0 < b < len(offs) - 1:              # between bins
                    l0, c0, r0 = sc[a, b - 1], sc[a, b], sc[a, b + 1]
                    den = l0 - 2 * c0 + r0
                    if den < -1e-9:
                        o += float(np.clip(0.5 * (l0 - r0) / den, -0.5, 0.5)) * step
                best = dict(score=float(sc[a, b]), offset=float(o), heading=float(th), width=float(widths[a]),
                            contrast=float(wk[a, b]), left=float(np.nan_to_num(cl[a, b])),
                            right=float(np.nan_to_num(cr[a, b])))
        return best
    widths = np.arange(prm.width_min, prm.width_max + 0.001, 0.08)
    best = look(np.radians(np.arange(-prm.max_heading_deg, prm.max_heading_deg + 0.1, 4.0)), widths, None)
    if best is None:
        return None
    th0, w0 = best['heading'], best['width']
    best = look(th0 + np.radians([-3, -2, -1, 0, 1, 2, 3]), np.unique(np.clip([w0 - 0.04, w0, w0 + 0.04], prm.width_min, prm.width_max)), best)
    best = look(best['heading'] + np.radians([-0.5, 0.5]), np.array([best['width']]), best)
    # how much of the distance ahead agrees
    y = lc[None, :] - (np.tan(best['heading']) * fc)[:, None] - best['offset']
    ins = (np.abs(y) < best['width'] / 2 - 0.02) & (w > 0)
    out = (np.abs(y) > best['width'] / 2) & (np.abs(y) < best['width'] / 2 + prm.band) & (w > 0)
    rows = total = 0
    for i in range(len(fc)):
        if ins[i].sum() >= 1 and out[i].sum() >= 2:
            total += 1
            rows += bed[i][out[i]].mean() - bed[i][ins[i]].mean() > 0.08
    best['rows'] = rows / max(total, 1) if total >= 0.3 * len(fc) else 0.0
    return best


def find_furrow(pts, green, has_colour, up_gravity, prm, rng, last_ground=None, prior=None):
    """pts (N,3) optical frame; green (N,) excess green; has_colour (N,) bool; up_gravity unit vector.

    Returns a Furrow. last_ground: (up, height) and prior: (offset, heading) of the previous frame."""
    r = Furrow()
    if len(pts) < prm.min_points:
        r.note = 'too few points'
        return r
    g = fit_ground(pts, up_gravity, prm, rng, last_ground)
    if g is None:
        r.note = 'ground not found'
        return r
    up, hcam = g
    r.up, r.height_cam = up, hcam
    fwd, left = ground_frame(up)
    ya = np.radians(prm.camera_yaw_deg)                   # camera pointing left: turn the frame back
    f0, l0 = pts @ fwd, pts @ left
    f = f0 * np.cos(ya) - l0 * np.sin(ya)
    l = f0 * np.sin(ya) + l0 * np.cos(ya) + prm.camera_left
    h = pts @ up + hcam
    ob = (f > 0.25) & (f < prm.obstacle_far) & (np.abs(l) < prm.obstacle_half_width) & (h > prm.obstacle_height) & (h < 2.0)
    if ob.sum() > max(25, prm.obstacle_share * len(pts)):
        r.note = f'something is standing {f[ob].min():.1f} m ahead'
        return r
    nx, ny = int((prm.far - prm.near) / prm.cell), int(2 * prm.side / prm.cell)
    fc = prm.near + (np.arange(nx) + 0.5) * prm.cell
    lc = -prm.side + (np.arange(ny) + 0.5) * prm.cell
    low = (h > -0.35) & (h < 0.6)
    n_h, (mh,) = _grid(f[low], l[low], prm, [h[low]])
    kc = has_colour & low
    n_c, (mg,) = _grid(f[kc], l[kc], prm, [green[kc]])
    r.grid = dict(fc=fc, lc=lc, green=mg, height=mh, n_c=n_c, n_h=n_h)
    wc, wh = np.minimum(n_c, 4) / 4, np.minimum(n_h, 4) / 4
    if (wc > 0).sum() < 80 and (wh > 0).sum() < 80:
        r.note = 'too little ground in view'
        return r

    found = {}
    # colour: the split between straw and crop follows the frame, near the expected value
    vals = mg[wc > 0]
    split = prm.green_split
    if len(vals) > 80:
        lo, hi = np.percentile(vals, [12, 88])
        split = float(np.clip((lo + hi) / 2, 0.5 * prm.green_split, 1.6 * prm.green_split))
        if hi - lo > 0.05:
            bed_c = 1 / (1 + np.exp(-np.clip((mg - split) / prm.green_soft, -20, 20)))
            c = _search(bed_c, wc, prm, fc, lc, prior)
            if c:
                found['colour'] = c
                found['_bed_c'] = bed_c
    # height: relative to the local level at each distance, so a slope doesn't matter
    if (wh > 0).sum() > 80:
        lev = np.full(nx, np.nan)
        for i in range(nx):
            v = mh[i][wh[i] > 0]
            if len(v) > 8:
                lev[i] = np.median(v)
        dh = np.where(np.isnan(lev)[:, None], 0, mh - np.nan_to_num(lev)[:, None])
        spread = np.percentile(dh[wh > 0], 88) - np.percentile(dh[wh > 0], 12)
        if spread > 0.02:
            bed_h = 1 / (1 + np.exp(-np.clip(dh / prm.height_soft, -20, 20)))
            e = _search(bed_h, wh, prm, fc, lc, prior)
            if e:
                found['height'] = e
                found['_bed_h'] = bed_h
    r.by = {k: v for k, v in found.items() if not k.startswith('_')}

    def clear(d, extra=0.0):
        return d is not None and d['contrast'] >= prm.min_contrast + extra and d['rows'] >= prm.min_rows
    c, e = found.get('colour'), found.get('height')
    use, source = None, ''
    if c and e and '_bed_c' in found and '_bed_h' in found:
        # both at once: where they both see bed (or both furrow) the evidence adds up
        bc, bh = found['_bed_c'], found['_bed_h']
        both = (wc > 0) & (wh > 0)
        mix = np.where(both, 0.6 * bc + 0.4 * bh, np.where(wc > 0, bc, bh))
        m = _search(mix, np.maximum(wc, wh), prm, fc, lc, prior)
        if clear(m):
            use, source = m, 'both'
        if clear(c, 0.05) and clear(e, 0.05) and (
                abs(c['offset'] - e['offset']) > prm.agree_m
                or abs(np.degrees(c['heading'] - e['heading'])) > prm.agree_deg):
            r.note = (f'colour and depth disagree ({c["offset"]:+.2f} m {np.degrees(c["heading"]):+.0f} deg vs '
                      f'{e["offset"]:+.2f} m {np.degrees(e["heading"]):+.0f} deg)')
            return r
    # one alone must be clearer to count
    if use is None:
        if clear(c, 0.08):
            use, source = c, 'colour'
        elif prm.allow_height_only and clear(e, 0.12):
            use, source = e, 'height'
    if use is None:
        best = max([d for d in (c, e) if d], key=lambda d: d['contrast'], default=None)
        r.note = ('no furrow: nothing separates furrow from beds' if best is None
                  else f'no clear furrow (contrast {best["contrast"]:.2f}, support {100 * best["rows"]:.0f}%)')
        return r
    if source != 'height' and (c is None or c['contrast'] < prm.colour_contrast):
        r.note = 'colour does not show beds on both sides'
        return r
    if abs(np.degrees(use['heading'])) > prm.max_heading_deg - 1.0 or abs(use['offset']) > prm.max_offset - 0.03:
        r.note = f'best match is at the edge of the search ({np.degrees(use["heading"]):+.0f} deg, {use["offset"]:+.2f} m)'
        return r
    r.valid, r.source = True, source
    r.offset, r.heading, r.width, r.contrast = use['offset'], use['heading'], use['width'], use['contrast']
    need = 0.7 * prm.min_contrast
    if use['left'] > need:
        r.left = r.width / 2 + r.offset
    if use['right'] > need:
        r.right = r.width / 2 - r.offset
    return r


class Engine:
    """Everything between camera images and an answer: shared by the live node and the replay."""

    def __init__(self, prm=None, smoothing=0.4, seed=0):
        self.prm = prm or FusionParams()
        self.smoothing = smoothing                 # weight of the newest frame (1 = none)
        self.rng = np.random.default_rng(seed)
        self.Kd = self.Kc = self.R = self.t = None
        self.up = None
        self.ground = None
        self.prior = None
        self.last_t = None
        self.out = None                            # smoothed (offset, heading, width)

    def on_accel(self, a, dt=0.005):
        """Accelerometer reading (m/s2, camera frame): slowly follows which way is up."""
        n = float(np.linalg.norm(a))
        if not 8.5 < n < 11.0:
            return
        u = np.asarray(a, float) / n
        self.up = u if self.up is None else self.up + min(1.0, dt / 0.5) * (u - self.up)
        self.up = self.up / np.linalg.norm(self.up)

    def ready(self):
        return all(x is not None for x in (self.Kd, self.Kc, self.R, self.t, self.up))

    def process(self, depth, rgb, t):
        """depth (H,W): mm uint16 or m; rgb (H,W,3); t seconds. Returns a Furrow (smoothed)."""
        d = depth.astype(np.float32) / 1000 if depth.dtype == np.uint16 else depth
        pts = depth_to_points(d, self.Kd)
        pts = pts[pts[:, 2] < 3.5]
        if len(pts) > 30000:
            pts = pts[::len(pts) // 30000 + 1]
        colours, has = colour_points(pts, self.R, self.t, self.Kc, rgb)
        if self.last_t is not None and (t < self.last_t or t - self.last_t > 1.0):
            self.ground = self.prior = self.out = None
        r = find_furrow(pts, excess_green(colours), has, self.up, self.prm, self.rng, self.ground, self.prior)
        if r.up is not None:
            self.ground = (r.up, r.height_cam)
        if r.valid:
            self.last_t = t
            self.prior = (r.offset, r.heading)
            a = self.smoothing
            new = np.array([r.offset, r.heading, r.width])
            self.out = new if self.out is None else (1 - a) * self.out + a * new
            r.offset, r.heading, r.width = (float(x) for x in self.out)
        elif self.last_t is not None and t - self.last_t > 0.5:
            self.prior = self.out = None
        return r


def draw(r, prm, size=420):
    """Top-down picture (BGR): green = crop, brown = straw, with the furrow that was found."""
    import cv2
    img = np.zeros((size, size, 3), np.uint8)
    s = size / (2 * prm.side)
    fs = size / (prm.far + 0.1)

    def px(f, left):
        return int(size / 2 - left * s), int(size - f * fs)
    if r.grid is not None:
        g = r.grid
        for i, f in enumerate(g['fc']):
            for j, y in enumerate(g['lc']):
                if g['n_c'][i, j] > 0:
                    k = float(np.clip((g['green'][i, j] + 0.03) / 0.2, 0, 1))
                    col = (int(50 * (1 - k)), int(80 + 120 * k), int(150 * (1 - k)))
                elif g['n_h'][i, j] > 0:
                    col = (45, 45, 45)
                else:
                    continue
                x, v = px(f + prm.cell / 2, y + prm.cell / 2)
                cv2.rectangle(img, (x, v), (x + int(s * prm.cell) + 1, v + int(fs * prm.cell) + 1), col, -1)
    c = (0, 255, 255) if r.valid else (0, 0, 255)
    if r.valid:
        for e in (0.0, r.width / 2, -r.width / 2):
            p = [px(f, r.offset + e + np.tan(r.heading) * f) for f in (0.0, prm.far)]
            cv2.line(img, p[0], p[1], c if e == 0 else (255, 255, 255), 2 if e == 0 else 1)
    cv2.circle(img, px(0, 0), 6, (255, 100, 100), -1)
    text = (f'{r.source} off {r.offset:+.2f} m  hdg {np.degrees(r.heading):+.0f}  w {r.width:.2f}  c {r.contrast:.2f}'
            if r.valid else r.note[:52])
    cv2.putText(img, text, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1, cv2.LINE_AA)
    return img
