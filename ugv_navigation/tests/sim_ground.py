"""Synthetic RealSense D435i on the UGV: colour + depth images of textured ground, gyro and accel.

The camera sits camera_x ahead of the robot centre, camera_z above the ground, tilted down by
pitch_deg, like the real mount (0.17 m, 10.9 deg). The ground is straw-coloured noise with
green patches (plants) that stand 0.15 m above it in the depth image, so the odometry has to
leave them out. Robot frame: x forward, y left, z up; world: x, y on the ground.
"""
import math

import cv2
import numpy as np

WC, HC = 640, 480
KC = np.array([[615.0, 0, 320], [0, 615.0, 240], [0, 0, 1]])
WD, HD = 424, 240
KD = np.array([[212.0, 0, 212], [0, 212.0, 120], [0, 0, 1]])
R_DC = np.eye(3)                       # depth -> colour rotation
T_DC = np.array([0.015, 0.0, 0.0])     # depth -> colour translation, m
TEX_RES = 0.004                        # m per texture pixel
TEX_SIZE = 8000                        # 32 m square, centred on the start


def camera_axes(pitch_deg):
    """Columns: optical x (right), y (down), z (forward) in the robot frame."""
    p = math.radians(pitch_deg)
    x = np.array([0.0, -1.0, 0.0])
    y = np.array([-math.sin(p), 0.0, -math.cos(p)])
    z = np.array([math.cos(p), 0.0, -math.sin(p)])
    return np.column_stack([x, y, z])


def make_ground(seed=4):
    rng = np.random.default_rng(seed)
    base = rng.normal(0, 1, (TEX_SIZE // 4, TEX_SIZE // 4)).astype(np.float32)
    base = cv2.resize(base, (TEX_SIZE, TEX_SIZE), interpolation=cv2.INTER_CUBIC)
    fine = cv2.GaussianBlur(rng.normal(0, 1, (TEX_SIZE, TEX_SIZE)).astype(np.float32), (0, 0), 1.2)
    v = 0.5 * base + 0.8 * fine
    v = (v - v.mean()) / v.std()
    straw = np.stack([150 + 40 * v, 125 + 35 * v, 70 + 25 * v], -1)            # RGB, straw
    plant = cv2.GaussianBlur((rng.random((TEX_SIZE // 50, TEX_SIZE // 50)) > 0.82).astype(np.float32), (3, 3), 0)
    plant = cv2.resize(plant, (TEX_SIZE, TEX_SIZE), interpolation=cv2.INTER_LINEAR) > 0.5
    green = np.stack([60 + 25 * v, 140 + 35 * v, 50 + 20 * v], -1)
    img = np.where(plant[..., None], green, straw)
    return np.clip(img, 0, 255).astype(np.uint8), plant


class Camera:
    def __init__(self, ground, plants, camera_x=0.20, camera_z=0.17, pitch_deg=10.9, plant_h=0.15):
        self.tex, self.plants = ground, plants.astype(np.uint8)
        self.M = camera_axes(pitch_deg)
        self.c = np.array([camera_x, 0.0, camera_z])
        self.plant_h = plant_h

    def _rays(self, K, w, h):
        u, v = np.meshgrid(np.arange(w) + 0.0, np.arange(h) + 0.0)
        return np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1)

    def _hit(self, pose, rays_opt, origin_opt):
        """World ground points hit by optical-frame rays from an optical-frame origin."""
        x, y, yaw = pose
        Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        Rwo = Rz @ self.M
        o = np.array([x, y, 0.0]) + Rz @ self.c + Rwo @ origin_opt
        d = rays_opt @ Rwo.T
        lam = np.where(d[..., 2] < -1e-6, -o[2] / np.minimum(d[..., 2], -1e-6), np.inf)
        with np.errstate(invalid='ignore'):
            g = o[None, None, :2] + d[..., :2] * np.where(np.isfinite(lam), lam, 1e3)[..., None]
        return g, lam

    def _tex_coords(self, gxy):
        mx = (gxy[..., 0] / TEX_RES + TEX_SIZE / 2).astype(np.float32)
        my = (gxy[..., 1] / TEX_RES + TEX_SIZE / 2).astype(np.float32)
        return mx, my

    def render(self, pose, rng=None):
        """Colour image (RGB uint8) and depth image (uint16 mm) at the robot pose (x, y, yaw)."""
        gxy, lam = self._hit(pose, self._rays(KC, WC, HC), np.zeros(3))
        mx, my = self._tex_coords(gxy)
        img = cv2.remap(self.tex, mx, my, cv2.INTER_LINEAR, borderValue=(120, 160, 220))
        img[~np.isfinite(lam)] = (120, 160, 220)                                 # sky
        if rng is not None:
            img = np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
        # depth camera origin in the colour frame = T_DC (R = I)
        rays_d = self._rays(KD, WD, HD)
        gd, lam_d = self._hit(pose, rays_d, T_DC)
        z = lam_d * 1.0                                   # ray z component is 1 -> lam = depth
        mxd, myd = self._tex_coords(gd)
        plant = cv2.remap(self.plants, mxd, myd, cv2.INTER_NEAREST, borderValue=0) > 0
        # a plant raises the surface: the ray stops plant_h early, roughly
        drop = self.plant_h / max(math.sin(math.radians(10.9)), 0.1)
        z = np.where(plant, np.maximum(z - 0.5 * drop * 0.3, 0.2), z)
        if rng is not None:
            z = z * (1 + rng.normal(0, 0.01, z.shape))
        z[~np.isfinite(z) | (z > 6)] = 0
        return img, (z * 1000).astype(np.uint16)

    def accel(self):
        """Accelerometer at rest in the camera frame (points up, 9.81 m/s2)."""
        return self.M.T @ np.array([0.0, 0.0, 9.81])

    def gyro(self, yaw_rate):
        return self.M.T @ np.array([0.0, 0.0, yaw_rate])
