#!/usr/bin/env python3
"""Two-stage stereo calibration from saved image pairs.

Stage 1: calibrate each camera on its own, using every image where that
         camera sees the board (edges and corners are easy to cover).
Stage 2: calibrate the pair with the lens values locked, using only
         images where both cameras see the board.

Usage:
  python3 calib_compute.py --dir ~/stereo/calib_imgs --cols 6 --rows 9 --square 0.021
Writes left.yaml and right.yaml into --out (default ~/.ros/camera_info/new).
"""
import argparse
import glob
import os

import cv2
import numpy as np

CRIT = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)


def find_corners(gray, pattern):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, c = cv2.findChessboardCorners(gray, pattern, flags)
    if not ok:
        return None
    c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1), CRIT)
    return np.asarray(c, np.float32).reshape(-1, 1, 2)


def same_order(cl, cr):
    """Make the right corners run in the same order as the left ones."""
    dl = cl[-1, 0] - cl[0, 0]
    dr = cr[-1, 0] - cr[0, 0]
    return cr if float(np.dot(dl, dr)) > 0 else cr[::-1].copy()


def write_yaml(path, name, size, K, D, R, P):
    def row(a):
        return '[' + ', '.join(repr(float(x)) for x in np.asarray(a).ravel()) + ']'
    with open(path, 'w') as f:
        f.write(f'image_width: {size[0]}\nimage_height: {size[1]}\ncamera_name: {name}\n')
        f.write(f'camera_matrix:\n  rows: 3\n  cols: 3\n  data: {row(K)}\n')
        f.write('distortion_model: plumb_bob\n')
        f.write(f'distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: {row(np.asarray(D).ravel()[:5])}\n')
        f.write(f'rectification_matrix:\n  rows: 3\n  cols: 3\n  data: {row(R)}\n')
        f.write(f'projection_matrix:\n  rows: 3\n  cols: 4\n  data: {row(P)}\n')


def coverage(points, size, grid=3):
    """Fraction of a grid x grid split of the image that holds any corner."""
    hit = np.zeros((grid, grid), bool)
    for c in points:
        xs = np.clip((c[:, 0, 0] / size[0] * grid).astype(int), 0, grid - 1)
        ys = np.clip((c[:, 0, 1] / size[1] * grid).astype(int), 0, grid - 1)
        hit[ys, xs] = True
    return hit


def mono(name, img_pts, objp, size, flags):
    obj = [objp] * len(img_pts)
    rms, K, D, rv, tv = cv2.calibrateCamera(obj, img_pts, size, None, None, flags=flags)
    # tilt of each board relative to the camera, in degrees
    tilts = [np.degrees(np.arccos(abs(cv2.Rodrigues(r)[0][2, 2]))) for r in rv]
    hit = coverage(img_pts, size)
    print(f'\n[{name}] {len(img_pts)} images, RMS reprojection error {rms:.3f} px')
    print(f'  fx={K[0,0]:.1f} fy={K[1,1]:.1f} cx={K[0,2]:.1f} cy={K[1,2]:.1f}')
    print(f'  distortion k1={D.ravel()[0]:.4f} k2={D.ravel()[1]:.4f}')
    tilted = sum(t > 25 for t in tilts)
    print(f'  boards tilted >25 deg: {tilted} of {len(tilts)}')
    if tilted < 8:
        print('  note: fewer than 8 strongly tilted boards; the focal length is less certain. '
              'Capture more poses tilted 30-45 deg.')
    print('  coverage (3x3 grid, # = has corners):')
    for r in hit:
        print('    ' + ' '.join('#' if v else '.' for v in r))
    return rms, K, D


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=os.path.expanduser('~/stereo/calib_imgs'))
    ap.add_argument('--cols', type=int, default=6, help='inner corners along one side')
    ap.add_argument('--rows', type=int, default=9, help='inner corners along the other side')
    ap.add_argument('--square', type=float, default=0.021, help='square size in metres')
    ap.add_argument('--out', default=os.path.expanduser('~/.ros/camera_info/new'))
    ap.add_argument('--k3', action='store_true', help='also fit a third radial distortion term')
    ap.add_argument('--alpha', type=float, default=0.0,
                    help='rectification crop: 0 = crop to valid pixels (narrower view), '
                         '1 = keep all pixels (widest view, black borders)')
    a = ap.parse_args()

    pattern = (a.cols, a.rows)
    objp = np.zeros((a.cols * a.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square

    lefts = sorted(glob.glob(os.path.join(a.dir, 'left_*.png')))
    if not lefts:
        raise SystemExit(f'no left_*.png images in {a.dir}')

    L, R, pairs, size = [], [], [], None
    for lp in lefts:
        rp = lp.replace('left_', 'right_')
        gl = cv2.imread(lp, cv2.IMREAD_GRAYSCALE)
        gr = cv2.imread(rp, cv2.IMREAD_GRAYSCALE) if os.path.exists(rp) else None
        if gl is None:
            continue
        size = (gl.shape[1], gl.shape[0])
        cl = find_corners(gl, pattern)
        cr = find_corners(gr, pattern) if gr is not None else None
        if cl is not None:
            L.append(cl)
        if cr is not None:
            R.append(cr)
        if cl is not None and cr is not None:
            pairs.append((cl, same_order(cl, cr)))
    print(f'Images: {len(lefts)}  board found: left {len(L)}, right {len(R)}, both {len(pairs)}')
    if len(L) < 10 or len(R) < 10 or len(pairs) < 8:
        raise SystemExit('Not enough detections: aim for 25+ per camera and 15+ pairs.')

    flags = cv2.CALIB_ZERO_TANGENT_DIST | (0 if a.k3 else cv2.CALIB_FIX_K3)
    rmsL, KL, DL = mono('left', L, objp, size, flags)
    rmsR, KR, DR = mono('right', R, objp, size, flags)

    obj = [objp] * len(pairs)
    rms, _, _, _, _, Rot, T, _, _ = cv2.stereoCalibrate(
        obj, [p[0] for p in pairs], [p[1] for p in pairs],
        KL, DL, KR, DR, size, criteria=CRIT, flags=cv2.CALIB_FIX_INTRINSIC)
    angle = np.degrees(np.linalg.norm(cv2.Rodrigues(Rot)[0]))

    R1, R2, P1, P2, _, _, _ = cv2.stereoRectify(
        KL, DL, KR, DR, size, Rot, T, flags=cv2.CALIB_ZERO_DISPARITY, alpha=a.alpha)

    # epipolar check: after rectification, matching corners should share a row
    errs = []
    for cl, cr in pairs:
        ul = cv2.undistortPoints(cl, KL, DL, R=R1, P=P1)
        ur = cv2.undistortPoints(cr, KR, DR, R=R2, P=P2)
        errs.append(np.abs(ul[:, 0, 1] - ur[:, 0, 1]).mean())
    epi = float(np.mean(errs))

    t = T.ravel()
    fx_diff = abs(KL[0, 0] - KR[0, 0]) / ((KL[0, 0] + KR[0, 0]) / 2) * 100
    rect_diag = min(np.diag(R1).min(), np.diag(R2).min())
    print(f'\n[stereo] {len(pairs)} pairs, RMS {rms:.3f} px')
    print(f'  T = ({t[0]:+.4f}, {t[1]:+.4f}, {t[2]:+.4f}) m   baseline {np.linalg.norm(t)*1000:.1f} mm')
    print(f'  rotation between cameras: {angle:.2f} deg')
    print(f'  rectification diagonal min: {rect_diag:.4f}')
    print(f'  rectified focal length: {P1[0,0]:.1f}   epipolar error: {epi:.3f} px')

    checks = [
        ('mono RMS < 0.5 px (both cameras)', max(rmsL, rmsR) < 0.5),
        ('left/right fx within 6%', fx_diff < 6),
        ('T sideways ~ baseline, forward/vertical < 1 cm', abs(t[1]) < 0.01 and abs(t[2]) < 0.01),
        ('rotation between cameras < 5 deg', angle < 5),
        ('rectification diagonal >= 0.99', rect_diag >= 0.99),
        ('epipolar error < 0.5 px', epi < 0.5),
    ]
    print('\nChecks:')
    for label, ok in checks:
        print(f'  [{"PASS" if ok else "FAIL"}] {label}')

    os.makedirs(a.out, exist_ok=True)
    write_yaml(os.path.join(a.out, 'left.yaml'), 'left', size, KL, DL, R1, P1)
    write_yaml(os.path.join(a.out, 'right.yaml'), 'right', size, KR, DR, R2, P2)
    print(f'\nWrote left.yaml and right.yaml to {a.out}')
    if all(ok for _, ok in checks):
        print('All checks passed. Install with:\n  cp ' + os.path.join(a.out, '*.yaml') + ' ~/.ros/camera_info/')
    else:
        print('Some checks failed: do not install yet. Paste this output to review.')


if __name__ == '__main__':
    main()
