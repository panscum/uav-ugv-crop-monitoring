"""Simulated field for the merged depth + colour follower: a straw-filled furrow between grassy
beds, seen by the RealSense. Colours come from photos of the real field (29 Nov 2026)."""
import math

import numpy as np

STRAW, GREEN, SOIL = (135, 104, 70), (134, 133, 48), (122, 113, 93)


def scene(rng, width=0.40, drop=0.06, straw=0.03, spill=0.15, bare=0.15, plant=0.12, sun=0.0, off=0.0, yaw=0.0,
          cam=0.17, pitch=10.9, kind='row', person=None, dull=1.0, slope=0.0, nu=150, nv=100, rays=None, full=False):
    """Points (N,3) optical frame, rgb (N,3), has_colour (N,), gravity 'up'. off/yaw: the ROBOT is
    off metres left of the furrow centre and turned yaw degrees left."""
    th, psi = math.radians(pitch), math.radians(yaw)
    C = np.array([0, off, cam])
    cf = np.array([math.cos(th) * math.cos(psi), math.cos(th) * math.sin(psi), -math.sin(th)])
    cr = np.array([math.sin(psi), -math.cos(psi), 0])
    cd = np.cross(cf, cr)
    uu = np.tan(np.radians(np.linspace(-43, 43, nu)))
    vv = np.tan(np.radians(np.linspace(-28, 28, nv)))
    u, v = rays if rays is not None else np.meshgrid(uu, vv)
    D = cf + u.ravel()[:, None] * cr + v.ravel()[:, None] * cd
    res = 0.02
    gx, gy = np.arange(0, 4.0, res), np.arange(-1.6, 1.6, res)
    X, Y = np.meshgrid(gx, gy, indexing='ij')

    def noise(shape, k, amp):                          # smooth noise
        small = rng.normal(0, 1, (shape[0] // k + 2, shape[1] // k + 2))
        ix = np.linspace(0, small.shape[0] - 1.001, shape[0])
        iy = np.linspace(0, small.shape[1] - 1.001, shape[1])
        a, b = ix.astype(int), iy.astype(int)
        fa, fb = (ix - a)[:, None], (iy - b)[None, :]
        s = small[a][:, b] * (1 - fa) * (1 - fb) + small[a + 1][:, b] * fa * (1 - fb) \
            + small[a][:, b + 1] * (1 - fa) * fb + small[a + 1][:, b + 1] * fa * fb
        return amp * s
    bed = 1 / (1 + np.exp(-(np.abs(Y) - width / 2) / 0.035)) if kind == 'row' else np.ones_like(X)
    wob = noise(X.shape, 12, 0.02)
    bed = np.clip(bed + (noise(X.shape, 6, 0.12) if kind == 'row' else 0), 0, 1)
    H = drop * bed + noise(X.shape, 3, 0.008) + wob * 0.3 + slope * Y
    isg = bed > 0.5
    if kind == 'row':
        stray = noise(X.shape, 8, 1.0)
        isg &= ~(stray > np.quantile(stray, 1 - bare - 1e-9)) | False
        near = np.abs(Y) < width / 2 + spill
        isg &= ~(near & (noise(X.shape, 5, 1.0) > 0.6))
    if kind in ('green', 'straw', 'plain'):
        isg = np.full_like(isg, kind == 'green')
        H = noise(X.shape, 3, 0.008) + (noise(X.shape, 10, 0.02) if kind != 'plain' else 0)
    H += np.where(~isg, np.abs(noise(X.shape, 2, straw)), 0) if kind != 'plain' else 0
    blade = isg & (rng.random(X.shape) < 0.35)
    H += np.where(blade, rng.uniform(0.2, 1.0, X.shape) * plant, 0)
    z = np.full(len(D), np.nan)
    act = np.ones(len(D), bool)
    for s in np.concatenate([np.arange(0.2, 1.5, 0.01), np.arange(1.5, 3.4, 0.025)]):
        p = C + D[act] * s
        i, j = (p[:, 0] / res).astype(int), ((p[:, 1] + 1.6) / res).astype(int)
        inside = (i >= 0) & (i < len(gx)) & (j >= 0) & (j < len(gy))
        hit = np.zeros(len(p), bool)
        hit[inside] = p[inside, 2] < H[i[inside], j[inside]]
        if person is not None:
            hit |= (np.hypot(p[:, 0] - person, p[:, 1]) < 0.18) & (p[:, 2] > 0.02) & (p[:, 2] < 1.7)
        idx = np.flatnonzero(act)[hit]
        z[idx] = s
        act[idx] = False
        if not act.any():
            break
    k = np.isfinite(z)
    P = C + D[k] * z[k][:, None]
    i = np.clip((P[:, 0] / res).astype(int), 0, len(gx) - 1)
    j = np.clip(((P[:, 1] + 1.6) / res).astype(int), 0, len(gy) - 1)
    col = np.where(isg[i, j][:, None], GREEN, STRAW if kind != 'plain' else (120, 120, 120)).astype(float)
    soil = (~isg[i, j]) & (rng.random(len(P)) < 0.15) & (kind == 'row')
    col[soil] = SOIL
    col *= rng.normal(1, 0.18, (len(P), 1))             # shading
    col += rng.normal(0, 7, col.shape)
    if sun > 0:                                         # glare on the right: warm, washed out
        g = sun * np.clip(0.5 - P[:, 1], 0, 1)[:, None]
        col = col * (1 - 0.6 * g) + np.array([235, 205, 150]) * 0.6 * g
    m = col.mean(1, keepdims=True)
    col = np.clip(m + (col - m) * dull, 0, 255).astype(np.uint8)
    if full:                                            # every ray: depth (0 = none) and colour, for images
        allc = np.zeros((len(z), 3), np.uint8)
        allc[k] = col
        return np.nan_to_num(z), allc, (cr, cd, cf)
    pc = np.column_stack([u.ravel()[k] * z[k], v.ravel()[k] * z[k], z[k]])
    pc *= 1 + (0.006 * pc[:, 2] * rng.standard_normal(len(pc)))[:, None]
    has = np.abs(np.degrees(np.arctan(u.ravel()[k]))) < 28
    up = -(cd * 0) + np.array([0.0, 0.0, 1.0])
    up_cam = np.array([up @ cr, up @ cd, up @ cf])
    return pc, col, has, up_cam
