#!/usr/bin/env python3
"""Check corridor_geometry.py on simulated corridors seen by a stereo camera.

Builds a corridor (two walls and a floor) in world coordinates, places the
robot off-centre and turned, and generates the points the camera would see:
within its field of view, with depth noise that grows with distance, random
stray points, and mirror reflections below a shiny floor. Then checks that the
estimated offset and heading match the truth. No ROS needed.
  python3 tests/test_corridor_geometry.py
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from corridor_geometry import Params, Steering, estimate  # noqa: E402


def camera_points(width=1.6, robot_left=0.0, robot_yaw_deg=0.0, cam_height=0.30, pitch_deg=10.0,
                  floor=True, reflections=False, walls=('left', 'right'), seed=0, n=60000):
    rng = np.random.default_rng(seed)
    pts = []
    xs = rng.uniform(0, 6, n)
    if floor:
        pts.append(np.column_stack([xs, rng.uniform(-width / 2, width / 2, n), np.zeros(n)]))
    for side in walls:
        y = width / 2 if side == 'left' else -width / 2
        wall = np.column_stack([rng.uniform(0, 6, n), np.full(n, y), rng.uniform(0, 2.2, n)])
        pts.append(wall)
        if reflections:                                   # mirror image below a glossy floor
            refl = wall[: n // 3].copy()
            refl[:, 2] *= -1
            pts.append(refl)
    P = np.vstack(pts)
    P = np.vstack([P, rng.uniform([0, -2, -0.5], [6, 2, 2], (n // 20, 3))])   # stray points

    # camera pose in the world (x forward along the corridor, y left, z up)
    psi, th = np.radians(robot_yaw_deg), np.radians(pitch_deg)
    C = np.array([0.0, robot_left, cam_height])
    cf = np.array([np.cos(th) * np.cos(psi), np.cos(th) * np.sin(psi), -np.sin(th)])
    cr = np.array([np.sin(psi), -np.cos(psi), 0.0])
    cd = np.cross(cf, cr)
    D = P - C
    cam = np.column_stack([D @ cr, D @ cd, D @ cf])        # optical frame: x right, y down, z forward
    z = cam[:, 2]
    keep = (z > 0.3) & (z < 5) & (np.abs(cam[:, 0] / z) < np.tan(np.radians(28))) \
        & (np.abs(cam[:, 1] / z) < np.tan(np.radians(21)))
    cam = cam[keep]
    # stereo depth noise grows with distance squared (about 1 cm at 1 m)
    noise = 0.01 * (cam[:, 2] ** 2)[:, None] * rng.standard_normal((len(cam), 1))
    return cam + cam / np.linalg.norm(cam, axis=1, keepdims=True) * noise


def check(name, est, robot_left, yaw_deg, tol_offset=0.05, tol_heading_deg=3.0):
    true_offset, true_heading = -robot_left, -yaw_deg           # where the centre is, relative to the robot
    ok = (est.valid and abs(est.offset - true_offset) < tol_offset
          and abs(np.degrees(est.heading) - true_heading) < tol_heading_deg)
    width = f'{est.width:.2f}' if est.width else '-'
    print(f'{"OK  " if ok else "FAIL"} {name:40s} offset {est.offset:+.3f} (true {true_offset:+.3f})  '
          f'heading {np.degrees(est.heading):+5.1f} (true {true_heading:+5.1f})  width {width}  '
          f'floor fitted {est.floor_fitted}  {est.note}')
    assert ok, name


def main():
    prm = Params(camera_height=0.30, camera_pitch_deg=10.0)
    rng = np.random.default_rng(1)
    cases = [
        ('centred, straight', dict(robot_left=0.0, robot_yaw_deg=0.0)),
        ('20 cm left of centre', dict(robot_left=0.20, robot_yaw_deg=0.0)),
        ('15 cm right, turned 8 deg left', dict(robot_left=-0.15, robot_yaw_deg=8.0)),
        ('10 cm left, turned 12 deg right', dict(robot_left=0.10, robot_yaw_deg=-12.0)),
        ('shiny floor (reflections below it)', dict(robot_left=0.10, robot_yaw_deg=5.0, reflections=True)),
    ]
    # last_width is what the node remembers from earlier frames. When the robot is
    # turned, one wall can leave the ~56 deg field of view up close, and the estimate
    # continues from the other wall plus that remembered width.
    for name, kw in cases:
        check(name, estimate(camera_points(**kw), prm, last_width=1.6, rng=rng),
              kw['robot_left'], kw['robot_yaw_deg'])

    # Robot turned far enough that the left wall ahead crosses to its right (29 Nov 2026 test
    # drive, where it was read as a right wall and the steering flipped). Sides must not swap.
    for yaw, side in ((30.0, 'left'), (35.0, 'left'), (-30.0, 'right'), (-35.0, 'right')):
        for seed in range(3):
            est = estimate(camera_points(width=2.35, robot_left=0.7 * np.sign(yaw), robot_yaw_deg=yaw, cam_height=0.185,
                                         pitch_deg=11.5, walls=(side,), seed=seed), prm, last_width=2.35, rng=rng)
            other = est.right if side == 'left' else est.left
            assert other is None, (yaw, side, est.left, est.right)
            if est.valid:
                assert abs(np.degrees(est.heading) + yaw) < 5 and np.sign(est.offset) == -np.sign(yaw), (yaw, est)
    print('OK   turned 30-35 deg: a wall crossing the centre line keeps its side')

    # floor not visible: falls back to the configured camera height and pitch
    # (a stray plane through the points is sometimes taken for a floor; what matters is the result)
    for seed in range(5):
        est = estimate(camera_points(robot_left=0.1, robot_yaw_deg=-5.0, floor=False), prm,
                       rng=np.random.default_rng(seed))
        check(f'no floor visible, seed {seed}', est, 0.1, -5.0, tol_offset=0.08)

    # only the left wall visible: uses the width remembered from earlier frames
    est = estimate(camera_points(robot_left=0.1, robot_yaw_deg=4.0, walls=('left',)), prm,
                   last_width=1.6, rng=rng)
    check('only left wall, width remembered', est, 0.1, 4.0)

    # only one wall and no width known yet: no estimate, so the robot must not drive
    est = estimate(camera_points(walls=('right',)), prm, rng=rng)
    assert not est.valid, 'must not guess without a width'
    print('OK   one wall and no width: no estimate (robot would stop)')

    # steering signs: centre to the left -> steer left (positive)
    s = Steering(k_offset=1.0, k_heading=1.5, smoothing=1.0)
    left_of_centre = estimate(camera_points(robot_left=0.2), prm, rng=rng)
    assert s.update(left_of_centre) < 0, 'robot left of centre must steer right'
    s.reset()
    turned_left = estimate(camera_points(robot_yaw_deg=8.0), prm, rng=rng)
    assert s.update(turned_left) < 0, 'robot turned left must steer right'
    print('OK   steering signs: corrects back towards the centre line')


if __name__ == '__main__':
    main()
