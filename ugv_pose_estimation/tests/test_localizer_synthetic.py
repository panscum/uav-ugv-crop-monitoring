#!/usr/bin/env python3
"""
Synthetic end-to-end check of the drone-side pose estimate (no camera, no flight
controller, no hardware).

Renders the UGV's white plate (with a dark chassis) into a virtual camera with lens
distortion, from known drone poses (tilted, yawed, different heights, camera rotated),
runs the real detector (uav/xu4/car_detector.py) and the real projection
(uav/xu4/ugv_localizer.py: locate()), and checks the recovered UGV position and
heading against the truth.

    python3 tests/test_localizer_synthetic.py
"""
import argparse
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "uav", "xu4"))
sys.argv = sys.argv[:1]
import car_detector as cd          # noqa: E402
import ugv_localizer as L          # noqa: E402

W, H = 640, 480
K = np.array([[520.0, 0, 322], [0, 518.0, 236], [0, 0, 1]])
D = np.array([-0.25, 0.08, 0, 0, 0])
PLATE_L, PLATE_W, PLATE_H = 0.438, 0.204, 0.184          # the real UGV plate

POS_TOL_M, YAW_TOL_DEG, PLATE_H_TOL = 0.05, 3.0, 0.08


def render(R_nc, p_cam, ugv_ne, hdg_deg):
    """Image of the plate on a green field, seen from camera pose (R_nc, p_cam)."""
    rvec, _ = cv2.Rodrigues(R_nc.T)
    tvec = -R_nc.T @ p_cam
    hd = math.radians(hdg_deg)
    f, r, c = np.array([math.cos(hd), math.sin(hd)]), np.array([-math.sin(hd), math.cos(hd)]), np.array(ugv_ne)

    def poly(sx_list, ln, wd, z):
        pts = []
        for sx, sy in sx_list:
            q = c + sx * ln / 2 * f + sy * wd / 2 * r
            pts.append([q[0], q[1], z])
        pts = np.array(pts)
        dense = [pts[i] + t * (pts[(i + 1) % 4] - pts[i]) for i in range(4) for t in np.linspace(0, 1, 20, endpoint=False)]
        pp, _ = cv2.projectPoints(np.array(dense), rvec, tvec, K, D)
        return pp.reshape(-1, 2).astype(np.int32)

    corners = [(1, 1), (1, -1), (-1, -1), (-1, 1)]
    img = np.full((H, W, 3), (40, 110, 60), np.uint8)
    cv2.fillPoly(img, [poly(corners, PLATE_L * 1.3, PLATE_W * 1.7, 0.0)], (20, 20, 20))     # chassis/wheels
    cv2.fillPoly(img, [poly(corners, PLATE_L, PLATE_W, -PLATE_H)], (245, 245, 245))           # white plate
    return img


def run_case(name, roll, pitch, yaw, drone_ned, ugv_ne, hdg, cam_rot=0, height_source="local"):
    r_bc = L.rot_z(math.radians(cam_rot)) @ L.R_BODY_CAM0
    R_nb = L.r_ned_body(*map(math.radians, (roll, pitch, yaw)))
    p_cam = np.array(drone_ned, float)
    img = render(R_nb @ r_bc, p_cam, ugv_ne, hdg)
    det, _, _ = cd.PlateDetector(argparse.Namespace(**cd.DEFAULTS)).detect(img)
    if det is None:
        return name, False, "plate not detected"
    fd = dict(att=list(map(math.radians, (roll, pitch, yaw))), pos=p_cam.copy(), rng=None, origin=np.zeros(3))
    cfg = argparse.Namespace(plate_length=PLATE_L, plate_width=PLATE_W, plate_height=PLATE_H,
                             plate_pad_px=1.0, fixed_height=None, height_source=height_source,
                             att_sigma_deg=1.5, pix_sigma=2, pos_sigma=1.0, enu=False)
    res, err = L.locate(det, fd, K, D, r_bc, np.zeros(3), cfg)
    if res is None:
        return name, False, err
    e_pos = math.hypot(res["x"] - ugv_ne[0], res["y"] - ugv_ne[1])
    e_yaw = abs(math.degrees(L.fold_half_pi(res["yaw"] - math.radians(hdg))))
    h_true = -drone_ned[2]
    e_h = abs(res["h_all"]["plate"] - h_true) / h_true
    ok = e_pos < POS_TOL_M and e_yaw < YAW_TOL_DEG and e_h < PLATE_H_TOL
    return name, ok, "pos err %.3f m | yaw err %.1f deg | plate-height err %.1f%%" % (e_pos, e_yaw, 100 * e_h)


CASES = [
    ("level, UGV below", 0, 0, 0, (0, 0, -6), (0.4, 0.3), 30),
    ("tilted + yawed", 6, -4, 40, (5, 3, -8), (6.5, 2.0), 30),
    ("tilted, near edge", -8, 5, 130, (5, 3, -8), (3.5, 5.5), -60),
    ("camera rotated 90", 4, 3, -70, (2, -1, -6), (3.0, -2.0), 75),
    ("height from plate size", 6, -4, 40, (5, 3, -8), (6.5, 2.0), 30, 0, "plate"),
    ("low, 3 m", 3, 2, 10, (0, 0, -3), (0.6, -0.4), 10),
]

if __name__ == "__main__":
    failed = 0
    for case in CASES:
        name, ok, info = run_case(*case)
        failed += not ok
        print("%-24s %s  %s" % (name, "PASS" if ok else "FAIL", info))
    print("ALL PASSED" if not failed else "%d FAILED" % failed)
    sys.exit(1 if failed else 0)
