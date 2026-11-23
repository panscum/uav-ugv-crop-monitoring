"""Image operations for the stereo pair: brightness normalization and a preview.

Kept free of ROS so it can be tested on any machine with numpy and OpenCV.

Normalization works on the lightness channel only (LAB colour space), so the
published images keep their colour for the point cloud while the brightness
structure the matcher uses is made consistent between the two cameras:
  1. histogram matching: remap the right image's brightness distribution onto
     the left's, so a given grey level means the same thing in both;
  2. CLAHE: the same local contrast boost on both, to bring out texture in dim
     and flat areas.

Histogram matching can't recover detail a camera never recorded: stretching a
badly underexposed image mostly amplifies sensor noise and JPEG artefacts. So
the stretch is limited (max_stretch); if it hits the limit, the camera's own
exposure or gain needs fixing.
"""
import cv2
import numpy as np


class Normalizer:
    def __init__(self, clahe_clip=2.0, clahe_tiles=8, hist_match=True, hist_smooth=0.2,
                 max_stretch=2.0):
        """clahe_clip <= 0 disables CLAHE. hist_smooth is the weight of the newest
        frame in a running average of the histograms (1.0 = no smoothing); smoothing
        stops the brightness mapping flickering from frame to frame. max_stretch
        limits how much histogram matching may expand the right image's contrast."""
        self.hist_match = hist_match
        self.max_stretch = max_stretch
        self.stretch = 1.0        # contrast stretch matching wanted on the last frame
        self.limited = False      # True if that stretch was cut back to max_stretch
        self.hist_smooth = float(np.clip(hist_smooth, 0.01, 1.0))
        self.set_clahe(clahe_clip, clahe_tiles)
        self._hist = {'left': None, 'right': None}

    def set_clahe(self, clip, tiles):
        self.clahe = (cv2.createCLAHE(clipLimit=float(clip), tileGridSize=(int(tiles), int(tiles)))
                      if clip > 0 else None)

    def _cdf(self, side, channel):
        h = cv2.calcHist([channel], [0], None, [256], [0, 256]).ravel()
        h /= max(h.sum(), 1.0)
        prev = self._hist[side]
        if prev is not None:
            h = (1 - self.hist_smooth) * prev + self.hist_smooth * h
        self._hist[side] = h
        return np.cumsum(h)

    def match_lut(self, left_l, right_l):
        """Lookup table that maps right-image grey levels onto the left image's."""
        cdf_left = self._cdf('left', left_l)
        cdf_right = self._cdf('right', right_l)
        lut = np.clip(np.searchsorted(cdf_left, cdf_right), 0, 255).astype(np.float32)

        # How much wider the left image's brightness range is than the right's
        # (2nd to 98th percentile). Limit the stretch by blending the mapping
        # back towards "no change" when it would exceed max_stretch.
        def spread(cdf):
            return max(int(np.searchsorted(cdf, 0.98)) - int(np.searchsorted(cdf, 0.02)), 1)
        self.stretch = spread(cdf_left) / spread(cdf_right)
        self.limited = self.stretch > self.max_stretch
        if self.limited:
            identity = np.arange(256, dtype=np.float32)
            alpha = (self.max_stretch - 1) / (self.stretch - 1)
            lut = identity + alpha * (lut - identity)
        return np.clip(np.round(lut), 0, 255).astype(np.uint8)

    def __call__(self, left_bgr, right_bgr):
        lab_l = cv2.cvtColor(left_bgr, cv2.COLOR_BGR2LAB)
        lab_r = cv2.cvtColor(right_bgr, cv2.COLOR_BGR2LAB)
        L_l, L_r = lab_l[:, :, 0], lab_r[:, :, 0]
        if self.hist_match:
            L_r = cv2.LUT(L_r, self.match_lut(L_l, L_r))
        if self.clahe is not None:
            L_l, L_r = self.clahe.apply(L_l), self.clahe.apply(L_r)
        lab_l[:, :, 0], lab_r[:, :, 0] = L_l, L_r
        return (cv2.cvtColor(lab_l, cv2.COLOR_LAB2BGR),
                cv2.cvtColor(lab_r, cv2.COLOR_LAB2BGR))


def _label(img, text):
    cv2.putText(img, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
    cv2.putText(img, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)


def make_preview(raw, out=None, lines=True, scale=0.5, line_step=40):
    """Side-by-side view of the pair.

    raw: (left, right) camera images. out: (left, right) normalized images, or
    None. With out given, raw is shown on top and normalized below. Horizontal
    lines help check that features sit on the same row in both images (they
    should after rectification; before it, small offsets are normal)."""
    rows = [(raw, 'raw')]
    if out is not None:
        rows.append((out, 'normalized'))
    blocks = []
    for (left, right), tag in rows:
        l, r = left.copy(), right.copy()
        _label(l, f'left {tag}')
        _label(r, f'right {tag}')
        block = np.hstack([l, r])
        cv2.line(block, (l.shape[1], 0), (l.shape[1], block.shape[0]), (255, 255, 255), 1)
        if lines:
            for y in range(line_step, block.shape[0], line_step):
                cv2.line(block, (0, y), (block.shape[1], y), (0, 255, 0), 1)
        blocks.append(block)
    grid = np.vstack(blocks)
    if scale != 1.0:
        grid = cv2.resize(grid, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    return grid
