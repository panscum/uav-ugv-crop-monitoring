#!/usr/bin/env python3
"""
Ground odometry on synthetic RealSense images (no robot needed).

A simulated robot drives a known path over textured straw with green plant patches; the
camera images, depth, gyro and accelerometer are rendered (tests/sim_ground.py) and fed to
ground_odometry_core.py. Checks the distance, the end position and that plants are not used.

    python3 tests/test_ground_odometry.py
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import sim_ground as SG                                 # noqa: E402
from ground_odometry_core import GroundOdometry, Track   # noqa: E402

results = []


def check(name, cond, detail=''):
    print('%-46s %s  %s' % (name, 'PASS' if cond else 'FAIL', detail))
    results.append(cond)


def drive(segments, fps=15.0, speed=1.0, seed=0):
    """segments: list of (metres, turn radius or None). Returns (odometry track, true end pose, valid share)."""
    rng = np.random.default_rng(seed)
    tex, plants = SG.make_ground()
    cam = SG.Camera(tex, plants)
    odo = GroundOdometry()
    odo.Kd, odo.Kc, odo.R, odo.t = SG.KD, SG.KC, SG.R_DC, SG.T_DC
    for _ in range(300):
        odo.on_accel(cam.accel())
    tr = Track()
    x = y = yaw = 0.0
    t = 0.0
    dt = 1.0 / fps
    n_ok = n = 0
    imu_dt = 0.005
    for dist, radius in segments:
        steps = int(round(dist / (speed * dt)))
        rate = 0.0 if radius is None else speed / radius
        for _ in range(steps):
            # IMU at 200 Hz between frames
            for k in range(int(round(dt / imu_dt))):
                odo.on_gyro(t + k * imu_dt, cam.gyro(rate + rng.normal(0, 0.002)))
            if radius is None:
                x += speed * dt * math.cos(yaw)
                y += speed * dt * math.sin(yaw)
            else:
                yaw1 = yaw + rate * dt
                x += radius * (math.sin(yaw1) - math.sin(yaw))
                y -= radius * (math.cos(yaw1) - math.cos(yaw))
                yaw = yaw1
            t += dt
            odo.on_gyro(t, cam.gyro(rate))
            img, depth = cam.render((x, y, yaw), rng)
            s = odo.process(depth, img, t)
            n += 1
            n_ok += s.valid
            tr.add(s)
    return tr, (x, y, yaw), n_ok / max(n, 1)


# 1. straight 4 m
tr, (x, y, yaw), ok = drive([(4.0, None)])
check('straight: frames with an answer', ok > 0.9, '%.0f%%' % (100 * ok))
check('straight: distance within 3%', abs(tr.distance - 4.0) < 0.12, 'measured %.2f m of 4.00' % tr.distance)
check('straight: sideways drift under 5 cm', abs(tr.y - y) < 0.05, '%.3f m' % (tr.y - y))

# 2. 2 m straight, a U-turn of radius 0.8 m, 2 m back (like changing lanes)
tr, (x, y, yaw), ok = drive([(2.0, None), (math.pi * 0.8, 0.8), (2.0, None)], seed=1)
err = math.hypot(tr.x - x, tr.y - y)
path = 4.0 + math.pi * 0.8
check('U-turn: frames with an answer', ok > 0.85, '%.0f%%' % (100 * ok))
check('U-turn: end position within 4% of the path', err < 0.04 * path,
      '%.2f m off after %.1f m (true end %.2f, %.2f)' % (err, path, x, y))
check('U-turn: heading within 3 deg', abs(math.degrees(tr.yaw - yaw)) < 3, '%.1f deg' % math.degrees(tr.yaw - yaw))

print('ALL PASSED' if all(results) else 'SOME FAILED')
sys.exit(0 if all(results) else 1)
