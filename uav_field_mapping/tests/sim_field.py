"""
sim_field.py - a synthetic field and a simulated survey flight, for the tests.

The field (north/east metres from the origin): 9 crop beds 1.2 m wide with 0.6 m
straw lanes between them, 30 m long, running along BEARING degrees from north,
inside a strip of bare soil. Bed UNHEALTHY_BED is paler and sparser.

The camera is rendered with the same conventions as ugv_localizer.py (NED, ArduPilot
Euler angles, camera pointing down with the image top toward the nose), with lens
distortion, so a map built from these frames must come out in the right place.
"""
import json
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
XU4 = os.path.normpath(os.path.join(HERE, "..", "..", "ugv_pose_estimation", "uav", "xu4"))
sys.path.insert(0, XU4)
import ugv_localizer as L          # noqa: E402

BEARING = 30.0                     # beds run 30 deg east of north
ORIGIN_NE = np.array([2.0, -4.0])  # field corner, metres from the origin
LENGTH, WIDTH = 30.0, 15.0
BED_W, LANE_W = 1.2, 0.6
N_BEDS = 9
UNHEALTHY_BED = 3                  # 0-based, counted across the field
TEX_RES = 0.02                     # texture metres per pixel
TEX_N = (-15.0, 45.0)              # texture extent
TEX_E = (-20.0, 35.0)

W, H = 640, 480
K = np.array([[520.0, 0, 322], [0, 518.0, 236], [0, 0, 1]])
D = np.array([-0.12, 0.03, 0, 0, 0])

U = np.array([math.cos(math.radians(BEARING)), math.sin(math.radians(BEARING))])   # along beds
V = np.array([-U[1], U[0]])                                                          # across


def bed_truth():
    """Centre (n, e) of every bed, its across-field index and the bearing."""
    beds = []
    for k in range(N_BEDS):
        lo = k * (BED_W + LANE_W)
        hi = min(lo + BED_W, WIDTH)              # the last bed is cut off by the field edge
        if lo >= WIDTH:
            break
        s = (lo + hi) / 2
        beds.append(dict(k=k, centre=ORIGIN_NE + U * LENGTH / 2 + V * s, s=s, width=hi - lo))
    return beds


def make_texture(seed=1, neighbours=False):
    """neighbours=True adds crop OUTSIDE the field (a neighbouring bed and a bush), as the
    1 Dec 2026 flight saw, for testing the crop to the surveyed field."""
    rng = np.random.default_rng(seed)
    nr = int((TEX_N[1] - TEX_N[0]) / TEX_RES)
    nc = int((TEX_E[1] - TEX_E[0]) / TEX_RES)
    rows, cols = np.mgrid[0:nr, 0:nc]
    n = TEX_N[1] - (rows + 0.5) * TEX_RES
    e = TEX_E[0] + (cols + 0.5) * TEX_RES
    rel_n, rel_e = n - ORIGIN_NE[0], e - ORIGIN_NE[1]
    t = rel_n * U[0] + rel_e * U[1]
    s = rel_n * V[0] + rel_e * V[1]
    inside = (t >= 0) & (t <= LENGTH) & (s >= 0) & (s <= WIDTH)
    period = BED_W + LANE_W
    k = np.floor(s / period)
    in_bed = inside & ((s - k * period) < BED_W)
    img = np.empty((nr, nc, 3), np.float32)
    img[:] = (100, 120, 140)                                  # bare soil (BGR)
    img[inside] = (110, 165, 210)                             # straw
    healthy = (95, 150, 135)
    pale = (100, 146, 140)
    gaps = rng.random((nr, nc)) < 0.25                       # soil showing between plants
    bed_px = in_bed & ~((k == UNHEALTHY_BED) & gaps)
    img[bed_px] = healthy
    img[bed_px & (k == UNHEALTHY_BED)] = pale
    if neighbours:
        img[(t >= 6) & (t <= 18) & (s >= -5.5) & (s <= -2.5)] = healthy        # a bed beside the field
        img[(t - 33.5) ** 2 + (s - 6) ** 2 < 1.5 ** 2] = healthy               # a bush past its end
    noise = rng.normal(0, 10, (nr // 4 + 1, nc // 4 + 1, 1)).astype(np.float32)
    noise = cv2.resize(noise, (nc, nr), interpolation=cv2.INTER_LINEAR)[..., None]
    img += noise + rng.normal(0, 6, img.shape).astype(np.float32)
    return np.clip(img, 0, 255).astype(np.uint8)


class Renderer:
    def __init__(self, texture):
        self.tex = texture
        uu, vv = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
        pts = np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2)
        self.rays = np.hstack([cv2.undistortPoints(pts, K, D).reshape(-1, 2), np.ones((W * H, 1))])

    def render(self, roll, pitch, yaw, p_drone, cam_rot=0.0, ground_d=0.0):
        r_bc = L.rot_z(math.radians(cam_rot)) @ L.R_BODY_CAM0
        R_nc = L.r_ned_body(math.radians(roll), math.radians(pitch), math.radians(yaw)) @ r_bc
        rn = self.rays @ R_nc.T
        t = (ground_d - p_drone[2]) / np.maximum(rn[:, 2], 1e-6)
        n = p_drone[0] + t * rn[:, 0]
        e = p_drone[1] + t * rn[:, 1]
        mx = ((e - TEX_E[0]) / TEX_RES - 0.5).reshape(H, W).astype(np.float32)
        my = ((TEX_N[1] - n) / TEX_RES - 0.5).reshape(H, W).astype(np.float32)
        return cv2.remap(self.tex, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def survey_poses(alt=10.0, spacing=4.8, speed=2.0, fps=5.0, climb=True, seed=2):
    """Back-and-forth passes along the beds, plus a climb at the start (to be ignored)."""
    rng = np.random.default_rng(seed)
    poses = []
    t = 0.0
    if climb:
        for h in np.linspace(0.5, alt, 25):
            poses.append(dict(t=t, n=0.0, e=0.0, d=-h, roll=0.0, pitch=0.0, yaw=BEARING))
            t += 1 / fps
    lat = -1.0
    k = 0
    while lat <= WIDTH + 1.0:
        a0, a1 = (-3.0, LENGTH + 3.0) if k % 2 == 0 else (LENGTH + 3.0, -3.0)
        yaw = BEARING if k % 2 == 0 else BEARING + 180.0
        n_steps = int(abs(a1 - a0) / (speed / fps))
        for a in np.linspace(a0, a1, n_steps):
            p = ORIGIN_NE + U * a + V * lat
            poses.append(dict(t=t, n=float(p[0]), e=float(p[1]), d=-alt + rng.normal(0, 0.15),
                              roll=rng.normal(0, 1.5), pitch=-3.0 + rng.normal(0, 1.5),
                              yaw=(yaw + rng.normal(0, 2.0) + 180) % 360 - 180))
            t += 1 / fps
        lat += spacing
        k += 1
    return poses


def write_recording(folder, poses, renderer, cam_rot=0.0, rangefinder=False, ground_d=0.0, ugv=None, seed=3,
                    false_ugv=0.0):
    """A folder that looks like a ugv_localizer.py recording.

    ugv=(north, east, plate_yaw_deg): a parked UGV that the drone 'detects' (position with
    ~0.1 m noise) whenever it is within 4 m of the point below the drone. Not drawn in the images."""
    rng = np.random.default_rng(seed)
    os.makedirs(folder, exist_ok=True)
    calib = os.path.join(folder, "camera_calib.json")
    with open(calib, "w") as f:
        json.dump(dict(K=K.tolist(), D=D.tolist(), width=W, height=H), f)
    with open(os.path.join(folder, "run_info.json"), "w") as f:
        json.dump(dict(args=dict(calib=calib, cam_rot=cam_rot, cam_roll=0.0, cam_pitch=0.0,
                                 cam_offset="0,0,0", origin="ekf", enu=False)), f)
    vw = cv2.VideoWriter(os.path.join(folder, "raw_000.avi"), cv2.VideoWriter_fourcc(*"MJPG"), 5, (W, H))
    with open(os.path.join(folder, "detections.jsonl"), "w") as f:
        for i, p in enumerate(poses):
            img = renderer.render(p["roll"], p["pitch"], p["yaw"], np.array([p["n"], p["e"], p["d"]]),
                                  cam_rot, ground_d)
            vw.write(img)
            drone = {k: round(p[k], 3) for k in ("n", "e", "d", "roll", "pitch", "yaw")}
            if rangefinder:
                cr = math.cos(math.radians(p["roll"])) * math.cos(math.radians(p["pitch"]))
                drone["rng"] = round((ground_d - p["d"]) / cr, 3)
            line = dict(seq=i + 1, t=1.8e9 + p["t"], frame="takeoff_ned", found=False, world=True, drone=drone)
            if ugv is not None and math.hypot(ugv[0] - p["n"], ugv[1] - p["e"]) < 4.0 and p["d"] < -4.0:
                line.update(found=True, ugv=dict(x=round(ugv[0] + rng.normal(0, 0.1), 3),
                                                 y=round(ugv[1] + rng.normal(0, 0.1), 3), z=0.0,
                                                 yaw=round((ugv[2] + rng.choice([0.0, 180.0]) + rng.normal(0, 3)) % 360, 1),
                                                 sigma=0.5))
            elif false_ugv and p["d"] < -4.0 and rng.random() < false_ugv:     # a white object mistaken for it
                line.update(found=True, ugv=dict(x=round(p["n"] + rng.uniform(-4, 4), 3),
                                                 y=round(p["e"] + rng.uniform(-4, 4), 3), z=0.0,
                                                 yaw=round(rng.uniform(0, 360), 1), sigma=0.5))
            f.write(json.dumps(line) + "\n")
    vw.release()
